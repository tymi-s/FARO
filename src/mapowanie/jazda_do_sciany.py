"""Jazda do sciany z zapisem chmury punktow i pogladowa mapa (naped + IMU + lidar).

Robot jedzie prosto do przodu i zatrzymuje sie, gdy przod robota jest ok. CEL_OD_SCIANY [m] od przeszkody.
Przez caly czas zapisuje kazdy pomiar lidaru, kurs z zyroskopu i sterowanie silnikami do folderu
src/dane/przejazd_RRRRMMDD_GGMMSS/, a na koncu rysuje z nich pogladowa mape (mapa.png w tym folderze).

Przebieg:
  1. Sprawdzenie IMU i lidaru, odczyt odleglosci przed robotem (z ostatniej sekundy) i najblizszego obiektu.
  2. Enter = start. Robot stoi 2 s (kalibracja zyroskopu i skany na postoju). Jesli w tym czasie cos
     stanie tuz przed nim, nie rusza i mowi, gdzie to jest. Potem jedzie.
  3. Blisko sciany zwalnia, a silniki wylacza z wyprzedzeniem (przewidywanie z predkosci zblizania).
     Gdy cos nagle wejdzie przed robota, zatrzymuje sie i podaje, gdzie to jest.
  4. Stoi jeszcze 1 s (koncowe skany), zapisuje dane i rysuje mapy: mapa.png (chmura punktow
     i siatka zajetosci) oraz mapa_czysta.png (sciany z dlugosciami, katy w naroznikach, nozki).
Ctrl+C w kazdej chwili zatrzymuje silniki; zebrane do tej pory dane i tak zostana zapisane.

Lidar A1M8 nie mierzy blizej niz ok. 0,15 m od srodka glowicy (karta katalogowa), dlatego cel ma zapas:
20 cm od przodu robota to ok. 24 cm od srodka lidaru, wiec lidar widzi sciane do konca jazdy.

Uruchomienie (z folderu src):  uv run python mapowanie/jazda_do_sciany.py
"""
import csv
import json
import math
import subprocess
import threading
from collections import deque
from datetime import datetime
from pathlib import Path
from time import monotonic, sleep

from gpiozero import Motor
from rplidar import RPLidar, RPLidarException
from smbus2 import SMBus

# ============================ USTAWIENIA ============================
CEL_OD_SCIANY = 0.20        # [m] docelowa odleglosc przodu robota od sciany (z zapasem na martwa strefe lidaru)
PRZOD_OD_LIDARU = 0.04      # [m] od srodka glowicy lidaru do najbardziej wysunietego punktu przodu robota - ZMIERZ!
ZAPAS_HAMOWANIA = 0.02      # [m] silniki wylaczane o tyle wczesniej (droga hamowania); popraw po przejezdzie
MOC_JAZDY = 0.5             # moc (0-1) z daleka od sciany
MOC_DOJAZDU = 0.4           # moc w strefie zwalniania
STREFA_ZWALNIANIA = 0.50    # [m] od srodka lidaru; blizej jedziemy z MOC_DOJAZDU
MAX_CZAS_JAZDY = 20.0       # [s]
MAX_START = 5.0             # [m] przeszkoda przed robotem musi byc blizej, zeby ruszyc
POLOWA_KORYTARZA = 0.14     # [m] polowa szerokosci pasa przed robotem, w ktorym szukamy przeszkod
KOR = (1.05, 0.95, 1.05, 0.95)  # korekta mocy kol (fl, fr, rl, rr) wyznaczona w test_wspolpraca.py
TRZYMAJ_KURS = True         # regulator P: koryguje moc stron wedlug kursu z zyroskopu
KP_KURSU = 0.01             # [moc na stopien]
MAX_KOREKTY = 0.08          # [moc]
MAX_ODCHYLENIA = 20.0       # [stopnie] wieksze odchylenie kursu = awaryjne zatrzymanie

KAT_PRZODU = 180.0          # kat lidaru wskazujacy przod robota (wyznaczony w test_wspolpraca.py)
LIDAR_ZGODNIE_Z_ZEGAREM = True  # glowica A1 obraca sie zgodnie z ruchem wskazowek zegara (karta katalogowa)
ZASIEG_MIN = 0.15           # [m] minimalny zasieg A1M8-R5 (karta katalogowa: 0,15-12 m)
OKNO_PRZODU = 0.25          # [s] punkty przed robotem brane z tego okresu (ok. 1,4 obrotu lidaru)
OKNO_STARTU = 1.0           # [s] przed ruszeniem sprawdzamy dluzszy okres (bliskie przedmioty lidar lapie co kilka obrotow)
NAGLA_PRZESZKODA = 0.30     # [m] odczyt blizszy od przewidywanego o tyle = cos weszlo przed robota
DLUGOSC_ROBOTA = 0.20       # [m] tylko do rysunku
SZEROKOSC_ROBOTA = 0.22     # [m] tylko do rysunku (z kolami)
PORT_LIDARU = "/dev/ttyUSB0"
FOLDER_DANYCH = Path(__file__).resolve().parent.parent / "dane"

# ---- silniki (piny BCM: forward, backward, enable) ----
fl = Motor(forward=6, backward=5, enable=11, pwm=True)    # przednie lewe
fr = Motor(forward=13, backward=19, enable=22, pwm=True)  # przednie prawe
rl = Motor(forward=20, backward=16, enable=23, pwm=True)  # tylne lewe
rr = Motor(forward=8, backward=7, enable=12, pwm=True)    # tylne prawe
KOLA = (fl, fr, rl, rr)

# ---- IMU LSM6DSOX (I2C) ----
BUS, ADRES_IMU = 1, 0x6A
MDPS_NA_LSB = 8.75          # zyroskop +-250 dps


def stop():
    for k in KOLA:
        k.stop()


def ustaw_moc(moc, korekta=0.0):
    """Jazda do przodu; korekta > 0 wzmacnia lewa strone i oslabia prawa (skret w prawo)."""
    for k, kor, znak in zip(KOLA, KOR, (1, -1, 1, -1)):
        k.value = max(0.0, min(1.0, moc * kor + znak * korekta))
    return moc * KOR[0] + korekta, moc * KOR[1] - korekta


def throttled():
    try:
        return subprocess.check_output(["vcgencmd", "get_throttled"], text=True).strip()
    except (OSError, subprocess.CalledProcessError):
        return "get_throttled niedostepne"


def gyro_z(bus):
    d = bus.read_i2c_block_data(ADRES_IMU, 0x22, 6)
    v = (d[5] << 8) | d[4]
    v = v - 65536 if v & 0x8000 else v
    return v * MDPS_NA_LSB / 1000       # [stopnie/s], + = przeciwnie do wskazowek zegara


def do_ukladu_robota(kat, odl):
    """Pomiar lidaru -> uklad robota: x do przodu, y w lewo [m], poczatek w srodku glowicy lidaru."""
    phi = math.radians(KAT_PRZODU - kat if LIDAR_ZGODNIE_Z_ZEGAREM else kat - KAT_PRZODU)
    return odl * math.cos(phi), odl * math.sin(phi)


class WatekLidaru(threading.Thread):
    """Czyta lidar w tle pomiar po pomiarze, z czasem kazdego pomiaru.

    przod()       -> najblizsza przeszkoda w pasie przed robotem z ostatnich OKNO_PRZODU s,
    najblizszy()  -> najblizszy punkt ostatniego pelnego obrotu,
    nagrywaj=True -> zapis kazdego waznego pomiaru: (czas, nr obrotu, kat, odleglosc, jakosc).
    """

    def __init__(self):
        super().__init__(daemon=True)
        self.lock = threading.Lock()
        self.korytarz = deque()          # (czas, x, kat lidaru, odleglosc) punktow w pasie przed robotem
        self.ostatni_obrot = []          # [(kat, odl)] ostatni pelny obrot
        self.nr_obrotu = 0
        self.t_pomiaru = None            # czas ostatniego pomiaru (takze niewaznego)
        self.nagrywaj = False
        self.zapis = []
        self.blad = None
        self.gotowy = threading.Event()
        self.koniec = threading.Event()

    def run(self):
        lidar = None
        try:
            lidar = RPLidar(PORT_LIDARU)
            for proba in range(3):
                try:
                    self._czytaj(lidar)
                    break
                except RPLidarException as e:   # typowe po nieczystym zamknieciu poprzedniej sesji
                    if self.gotowy.is_set() or proba == 2:
                        raise
                    print(f"Lidar: {e} - ponawiam...")
                    lidar.stop()
                    lidar.clean_input()
                    sleep(0.5)
        except Exception as e:                  # blad lidaru ma zatrzymac robota, wiec go zapamietujemy
            self.blad = e
            self.gotowy.set()
        finally:
            if lidar is not None:
                try:
                    lidar.stop()
                    lidar.stop_motor()
                    lidar.disconnect()
                except Exception as e:
                    print("Blad zamykania lidaru:", e)

    def _czytaj(self, lidar):
        biezacy = []
        for nowy_obrot, jakosc, kat, odl_mm in lidar.iter_measures():
            t = monotonic()
            if self.koniec.is_set():
                return
            if nowy_obrot:
                with self.lock:
                    self.ostatni_obrot = biezacy
                    self.nr_obrotu += 1
                biezacy = []
                if self.nr_obrotu >= 2:          # pierwszy obrot bywa niepelny
                    self.gotowy.set()
            self.t_pomiaru = t
            if odl_mm <= 0:
                continue                         # pomiar niewazny: brak odbicia albo za blisko
            odl = odl_mm / 1000
            biezacy.append((kat, odl))
            if self.nagrywaj:
                self.zapis.append((t, self.nr_obrotu, kat, odl, jakosc))
            x, y = do_ukladu_robota(kat, odl)
            if x > 0 and abs(y) < POLOWA_KORYTARZA:
                with self.lock:
                    self.korytarz.append((t, x, kat, odl))
                    while t - self.korytarz[0][0] > max(4 * OKNO_PRZODU, OKNO_STARTU + 0.5):
                        self.korytarz.popleft()

    def przod(self, teraz, okno=OKNO_PRZODU):
        """Najblizsza przeszkoda przed robotem z ostatnich `okno` s: (odleglosc x [m], czas pomiaru,
        (kat lidaru, odleglosc)) albo (None, None, None)."""
        with self.lock:
            punkty = [p for p in self.korytarz if teraz - p[0] <= okno]
        if not punkty:
            return None, None, None
        t, x, kat, odl = min(punkty, key=lambda p: p[1])
        return x, t, (kat, odl)

    def najblizszy(self):
        with self.lock:
            obrot = list(self.ostatni_obrot)
        return min(obrot, key=lambda p: p[1]) if obrot else None


def opis_kierunku(x, y):
    kat = math.degrees(math.atan2(y, x))
    if abs(kat) < 10:
        return "prosto przed robotem"
    if abs(kat) > 170:
        return "prosto za robotem"
    return f"{abs(kat):.0f} stopni w {'lewo' if kat > 0 else 'prawo'} od przodu robota"


def opis_punktu(kat_odl):
    kat, odl = kat_odl
    return f"{opis_kierunku(*do_ukladu_robota(kat, odl))}, kat lidaru {kat:.0f}"


def pokaz_otoczenie(przod, punkt, najblizszy):
    if przod is None:
        print("Przed robotem: brak odczytu.")
    else:
        print(f"Przed robotem: {przod:.2f} m od srodka lidaru, czyli ok. {przod - PRZOD_OD_LIDARU:.2f} m "
              f"od przodu robota ({opis_punktu(punkt)}).")
    if najblizszy:
        kat, odl = najblizszy
        x, y = do_ukladu_robota(kat, odl)
        print(f"Najblizszy obiekt: {odl:.2f} m, {opis_kierunku(x, y)} (kat lidaru {kat:.0f}).")
        print("  Sprawdz, czy naprawde jest po tej stronie. Jesli nie, mapa bedzie odbita lustrzanie "
              "(zmien LIDAR_ZGODNIE_Z_ZEGAREM).")


def kalibruj(bus, czas):
    """Sredni odczyt zyroskopu na postoju = offset do odjecia."""
    suma, n, t_end = 0.0, 0, monotonic() + czas
    while monotonic() < t_end:
        suma += gyro_z(bus)
        n += 1
        sleep(0.01)
    return suma / n


def predkosc(historia, moc):
    """Predkosc zblizania do przeszkody [m/s]: regresja z ostatnich odczytow albo szacunek z mocy."""
    v_moc = 0.62 * moc                   # ok. 0,31 m/s przy mocy 0,5 (test_wspolpraca.py)
    if len(historia) >= 3 and historia[-1][0] - historia[0][0] >= 0.3:
        n = len(historia)
        tm = sum(h[0] for h in historia) / n
        xm = sum(h[1] for h in historia) / n
        licz = sum((h[0] - tm) * (h[1] - xm) for h in historia)
        mian = sum((h[0] - tm) ** 2 for h in historia)
        return min(max(-licz / mian, 0.5 * v_moc), 2.0 * v_moc)
    return v_moc


def jedz(bus, lidar, bias, t_ref, prog_stopu, imu_log, ster_log, wyniki):
    """Jazda do przodu az do przeszkody. Zwraca kurs [stopnie] w chwili zatrzymania."""
    yaw = maks_yaw = 0.0
    historia = deque()          # (czas pomiaru, odleglosc) kolejnych odczytow przodu, do predkosci
    postep = deque()            # te same odczyty z 2 s, do wykrywania braku postepu
    ostatni = None              # ostatni odczyt przodu: (odleglosc, czas pomiaru)
    przewid = None
    v = 0.0
    w_strefie = False
    nowa_przeszkoda = None      # przeszkoda, ktora pojawila sie w trakcie jazdy dalej od robota
    powod = None
    t_start = t_prev = monotonic()
    wyniki["t_start_jazdy_s"] = round(t_start - t_ref, 3)
    try:
        while powod is None:
            t = monotonic()
            gz = gyro_z(bus) - bias
            yaw += gz * (t - t_prev)
            t_prev = t
            maks_yaw = max(maks_yaw, abs(yaw))
            imu_log.append((t - t_ref, gz, yaw))

            x, tx, punkt = lidar.przod(t)
            nagla = None                # cos weszlo przed robota: odczyt duzo blizszy od przewidywanego
            if x is not None and przewid is not None and x < przewid - NAGLA_PRZESZKODA:
                nagla = (x, punkt)
                if x > STREFA_ZWALNIANIA:   # daleko: robot podjedzie do niej jak do sciany, ale to zapamietujemy
                    nowa_przeszkoda = nagla
            if x is not None:
                if not historia or tx != historia[-1][0]:
                    historia.append((tx, x))
                    postep.append((tx, x))
                ostatni = (x, tx)
            while historia and t - historia[0][0] > 0.8:
                historia.popleft()
            while postep and t - postep[0][0] > 2.0:
                postep.popleft()
            moc = MOC_DOJAZDU if w_strefie else MOC_JAZDY
            v = predkosc(historia, moc)
            if ostatni is not None:
                przewid = ostatni[0] - v * (t - ostatni[1])   # gdzie jest przeszkoda teraz

            # ---- warunki zatrzymania, od najwazniejszych ----
            if lidar.blad:
                powod = f"blad lidaru: {lidar.blad}"
            elif lidar.t_pomiaru is None or t - lidar.t_pomiaru > 0.5:
                powod = "lidar przestal wysylac dane"
            elif abs(yaw) > MAX_ODCHYLENIA:
                powod = f"kurs odchylil sie o {yaw:+.0f} stopni"
            elif nagla is not None and nagla[0] <= STREFA_ZWALNIANIA:
                powod = f"nagla przeszkoda {nagla[0]:.2f} m przed lidarem ({opis_punktu(nagla[1])})"
            elif przewid is not None and przewid <= prog_stopu:
                powod = "cel osiagniety" if nowa_przeszkoda is None else (
                    "zatrzymano przed przeszkoda, ktora pojawila sie w trakcie jazdy "
                    f"({nowa_przeszkoda[0]:.2f} m przed lidarem, {opis_punktu(nowa_przeszkoda[1])})")
            elif ostatni is None and t - t_start > 0.5:
                powod = "brak odczytu przed robotem"
            elif ostatni is not None and t - ostatni[1] > 0.4:
                powod = ("przeszkoda blizej niz zasieg lidaru (stop z przewidywania)"
                         if przewid is not None and przewid < STREFA_ZWALNIANIA else "brak odczytu przed robotem")
            elif t - t_start > 2.5 and postep and postep[0][0] < t - 1.5 and postep[0][1] - postep[-1][1] < 0.02:
                powod = "robot nie zbliza sie do przeszkody (za mala moc?)"
            elif t - t_start > MAX_CZAS_JAZDY:
                powod = f"uplynal limit czasu {MAX_CZAS_JAZDY:.0f} s"
            if powod:
                break

            if przewid is not None and przewid <= STREFA_ZWALNIANIA:
                w_strefie = True
            moc = MOC_DOJAZDU if w_strefie else MOC_JAZDY
            korekta = max(-MAX_KOREKTY, min(MAX_KOREKTY, KP_KURSU * yaw)) if TRZYMAJ_KURS else 0.0
            lewa, prawa = ustaw_moc(moc, korekta)
            ster_log.append((t - t_ref, lewa, prawa, x, przewid, v, "dojazd" if w_strefie else "jazda"))
            sleep(0.01)
    finally:
        stop()
    t_stop = monotonic()
    ster_log.append((t_stop - t_ref, 0.0, 0.0, None, przewid, v, "stop"))
    wyniki.update(
        powod=powod,
        czas_jazdy_s=round(t_stop - t_start, 2),
        t_stop_s=round(t_stop - t_ref, 3),
        kurs_przy_stopie_deg=round(yaw, 2),
        maks_odchylenie_kursu_deg=round(maks_yaw, 2),
        ostatni_odczyt_przodu_m=None if ostatni is None else round(ostatni[0], 3),
        przewidywana_przy_stopie_m=None if przewid is None else round(przewid, 3),
        predkosc_przy_stopie_mps=round(v, 3),
    )
    print(f"Zatrzymano: {powod} (po {t_stop - t_start:.1f} s, kurs {yaw:+.1f} stopni).")
    return yaw


def postoj(bus, bias, czas, t_ref, yaw, imu_log):
    """Robot stoi; dalej liczymy kurs (np. obrot przy hamowaniu)."""
    t_prev = monotonic()
    t_end = t_prev + czas
    while monotonic() < t_end:
        t = monotonic()
        gz = gyro_z(bus) - bias
        yaw += gz * (t - t_prev)
        t_prev = t
        imu_log.append((t - t_ref, gz, yaw))
        sleep(0.01)
    return yaw


def zapisz(folder, t_ref, zapis_lidaru, imu_log, ster_log, info):
    folder.mkdir(parents=True, exist_ok=True)
    with open(folder / "punkty.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "nr_obrotu", "kat_deg", "odl_m", "jakosc"])
        for t, nr, kat, odl, q in zapis_lidaru:
            w.writerow([f"{t - t_ref:.4f}", nr, f"{kat:.3f}", f"{odl:.4f}", q])
    with open(folder / "imu.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "gz_dps", "kurs_deg"])
        for t, gz, yaw in imu_log:
            w.writerow([f"{t:.4f}", f"{gz:.3f}", f"{yaw:.3f}"])
    with open(folder / "sterowanie.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "moc_lewa", "moc_prawa", "przod_m", "przewidywana_m", "v_mps", "faza"])
        for t, ml, mp, x, pr, v, faza in ster_log:
            w.writerow([f"{t:.4f}", f"{ml:.3f}", f"{mp:.3f}", "" if x is None else f"{x:.4f}",
                        "" if pr is None else f"{pr:.4f}", f"{v:.3f}", faza])
    (folder / "info.json").write_text(json.dumps(info, indent=2, ensure_ascii=False), encoding="utf-8")


def main():
    cel_lidaru = CEL_OD_SCIANY + PRZOD_OD_LIDARU    # docelowa odleglosc od srodka lidaru
    prog_stopu = cel_lidaru + ZAPAS_HAMOWANIA
    nazwy = ["CEL_OD_SCIANY", "PRZOD_OD_LIDARU", "ZAPAS_HAMOWANIA", "MOC_JAZDY", "MOC_DOJAZDU",
             "STREFA_ZWALNIANIA", "POLOWA_KORYTARZA", "KOR", "TRZYMAJ_KURS", "KP_KURSU", "KAT_PRZODU",
             "LIDAR_ZGODNIE_Z_ZEGAREM", "ZASIEG_MIN", "DLUGOSC_ROBOTA", "SZEROKOSC_ROBOTA"]
    info = {"data": datetime.now().isoformat(timespec="seconds"),
            "ustawienia": {n: globals()[n] for n in nazwy},
            "wyniki": {"powod": "nie wystartowano"}}
    wyniki = info["wyniki"]
    wyniki["throttled_przed"] = throttled()
    print("Przed startem:", wyniki["throttled_przed"])
    if cel_lidaru < ZASIEG_MIN:
        print(f"Uwaga: cel to {cel_lidaru:.2f} m od srodka lidaru, a lidar widzi od {ZASIEG_MIN:.2f} m. "
              "Ostatni odcinek robot przejedzie z przewidywania.")

    lidar = WatekLidaru()
    lidar.start()
    imu_log, ster_log = [], []
    t_ref = None
    try:
        with SMBus(BUS) as bus:
            if bus.read_byte_data(ADRES_IMU, 0x0F) != 0x6C:
                raise SystemExit("IMU: nieprawidlowy WHO_AM_I - sprawdz polaczenia.")
            bus.write_byte_data(ADRES_IMU, 0x12, 0x44)   # BDU, auto-inkrementacja adresu
            bus.write_byte_data(ADRES_IMU, 0x11, 0x40)   # zyroskop 104 Hz, +-250 dps
            if not lidar.gotowy.wait(10) or lidar.blad:
                raise SystemExit(f"Lidar nie odpowiada: {lidar.blad}")
            sleep(OKNO_STARTU)                       # zbieramy pelna sekunde odczytow przed ocena
            przod, _, punkt = lidar.przod(monotonic(), OKNO_STARTU)
            pokaz_otoczenie(przod, punkt, lidar.najblizszy())
            if przod is None or przod > MAX_START:
                raise SystemExit(f"Nie widze przeszkody przed robotem blizej niz {MAX_START:.0f} m - "
                                 "ustaw robota przodem do sciany.")
            if przod < prog_stopu + 0.15:
                raise SystemExit(f"Za blisko przeszkody: {przod:.2f} m od srodka lidaru ({opis_punktu(punkt)}). "
                                 "Usun ja albo odsun robota.")
            input("Enter = start (robot najpierw stoi 2 s), Ctrl+C = przerwij: ")

            t_ref = monotonic()
            lidar.nagrywaj = True
            print("Kalibracja zyroskopu 2 s - nie dotykaj robota...")
            bias = kalibruj(bus, 2.0)
            wyniki["bias_gz_dps"] = round(bias, 4)
            przod, _, punkt = lidar.przod(monotonic(), OKNO_STARTU)   # cos moglo wejsc przed robota
            if przod is None or przod < prog_stopu + 0.15:
                wyniki["powod"] = "przeszkoda przed robotem przy starcie"
                opis = "brak odczytu" if przod is None else f"{przod:.2f} m od srodka lidaru ({opis_punktu(punkt)})"
                print(f"Nie ruszam: przed robotem pojawila sie przeszkoda - {opis}.")
                return
            yaw = jedz(bus, lidar, bias, t_ref, prog_stopu, imu_log, ster_log, wyniki)
            yaw = postoj(bus, bias, 1.0, t_ref, yaw, imu_log)
            wyniki["kurs_koncowy_deg"] = round(yaw, 2)
    except KeyboardInterrupt:
        wyniki["powod"] = "przerwano (Ctrl+C)"
        print("\nPrzerwano.")
    finally:
        stop()
        lidar.nagrywaj = False
        lidar.koniec.set()
        lidar.join(timeout=5)
        wyniki["throttled_po"] = throttled()
        print("Po zakonczeniu:", wyniki["throttled_po"])
        if t_ref is not None:
            folder = FOLDER_DANYCH / f"przejazd_{datetime.now():%Y%m%d_%H%M%S}"
            zapisz(folder, t_ref, list(lidar.zapis), imu_log, ster_log, info)
            print(f"Zapisano dane: {folder} ({len(lidar.zapis)} punktow)")
            try:
                from mapa_przejazdu import chmura, zbuduj_mape
                from czysta_mapa import zbuduj_czysta_mape
                c = chmura(folder)      # dopasowanie skanow liczone raz, wspolne dla obu map
                zbuduj_mape(folder, c)
                zbuduj_czysta_mape(folder, c)
            except Exception as e:      # mapy nie sa potrzebne do zapisu danych
                print(f"Nie udalo sie narysowac mapy ({e}). Dane sa zapisane - mape mozna zrobic pozniej.")
            print("Kopia na laptopa (PowerShell):\n"
                  f"  scp -r tymon@faro.local:~/FARO/src/dane/{folder.name} "
                  "C:\\Users\\Tymon\\Desktop\\FARO\\src\\dane\\")


if __name__ == "__main__":
    main()
