"""Warstwa sprzetowa robota FARO: naped Mecanum, zyroskop LSM6DSOX i lidar RPLIDAR A1M8.

Zyroskop i lidar sa czytane w osobnych watkach, wiec petla sterowania i obliczenia SLAM-u nie gubia
pomiarow. Ten sam kod dziala w symulatorze (tests/symulator podmienia gpiozero, smbus2 i rplidar).

Uklad robota: x do przodu, y w lewo, poczatek w srodku glowicy lidaru; kurs dodatni przeciwnie
do ruchu wskazowek zegara (tak jak zyroskop).
"""
import bisect
import math
import subprocess
import threading
import time
from array import array

import numpy as np

# ---- konstrukcja robota (zmierzone w testach z 5.12.2026) ----
PINY = ((6, 5, 11), (13, 19, 22), (20, 16, 23), (8, 7, 12))   # (forward, backward, enable) kol fl, fr, rl, rr
KOR = (1.05, 0.95, 1.05, 0.95)  # korekta mocy kol (test_wspolpraca.py)
KAT_PRZODU = 180.0              # kat lidaru wskazujacy przod robota
LIDAR_ZGODNIE_Z_ZEGAREM = True  # glowica A1 obraca sie zgodnie z ruchem wskazowek zegara
PORT_LIDARU = "/dev/ttyUSB0"
ZASIEG_MIN = 0.15               # [m] minimalny zasieg lidaru (karta katalogowa A1M8)
PRZOD_OD_LIDARU = 0.04          # [m] od srodka glowicy lidaru do przodu robota
DLUGOSC_ROBOTA = 0.20           # [m] (obudowa 200 x 175 mm; wymiary potwierdzone przez autora 16.12.2026)
SZEROKOSC_ROBOTA = 0.22         # [m] z kolami
OBRYS = (PRZOD_OD_LIDARU - DLUGOSC_ROBOTA, PRZOD_OD_LIDARU, -SZEROKOSC_ROBOTA / 2, SZEROKOSC_ROBOTA / 2)
# (x_tyl, x_przod, y_prawo, y_lewo) wzgledem srodka lidaru
PROMIEN_BEZPIECZNY = 0.16       # [m] robot do planowania i hamowania to kwadrat +-16 cm wokol lidaru (> ZASIEG_MIN)
_R = max(PROMIEN_BEZPIECZNY, -OBRYS[0], OBRYS[1], -OBRYS[2], OBRYS[3])   # nigdy mniej niz prawdziwy obrys
OBRYS_BEZPIECZNY = (-_R, _R, -_R, _R)
# Lidar nie widzi blizej niz ZASIEG_MIN: gdyby robot planowal z obrysem rzeczywistym (np. 0,11 m z boku), mogl by
# podjechac do przeszkody, ktorej lidar juz nie widzi. Obrys bezpieczny jest rowny w kazdym kierunku i wiekszy
# od martwej strefy, wiec wszystko, co moze dotknac robota, jest dla lidaru widoczne. OBRYS sluzy tylko do
# odfiltrowania odbic od samego robota.

# ---- IMU LSM6DSOX (I2C) ----
BUS, ADRES_IMU = 1, 0x6A
MDPS_NA_LSB = 8.75              # zyroskop +-250 dps
OKRES_ZYRO = 0.008              # [s] odczyt ok. 100 razy na sekunde (zyroskop mierzy 104 razy/s)


def czas():
    return time.monotonic()


def czekaj(s):
    time.sleep(s)


def throttled():
    try:
        return subprocess.check_output(["vcgencmd", "get_throttled"], text=True).strip()
    except (OSError, subprocess.CalledProcessError):
        return "get_throttled niedostepne"


SCIEZKA_TEMP = "/sys/class/thermal/thermal_zone0/temp"


def temperatura():
    """Temperatura procesora [st. C] albo None, gdy odczyt jest niedostepny (np. na laptopie)."""
    try:
        with open(SCIEZKA_TEMP) as f:
            return int(f.read().strip()) / 1000.0
    except (OSError, ValueError):
        return None


def do_ukladu_robota(kat, odl):
    """Pomiary lidaru (kat [st.], odleglosc [m], tez tablice) -> uklad robota (x, y) [m]."""
    phi = np.radians(KAT_PRZODU - kat if LIDAR_ZGODNIE_Z_ZEGAREM else kat - KAT_PRZODU)
    return odl * np.cos(phi), odl * np.sin(phi)


KAT_OSI = 22.5                  # [st.] jazda najwyzej tyle od osi przod-tyl dostaje balans z kalibracji


class Naped:
    """Cztery kola Mecanum. ustaw(przod, lewo, obrot_ccw, moc): kierunek jazdy (przod, lewo) w ukladzie
    robota (dlugosc wektora bez znaczenia), najbardziej obciazone kolo dostaje moc `moc`;
    obrot_ccw to dodatkowa moc obrotu (korekta kursu), dodatnia = przeciwnie do wskazowek zegara.
    balans: wyrownanie lewej i prawej strony z kalibracji jazdy (kalibracja_jazdy.py), osobno dla jazdy
    do przodu i do tylu. Lewe kola dostaja moc * (1 + b), prawe moc * (1 - b). Jazda w bok i po skosie
    (dalej niz KAT_OSI od osi przod-tyl) go nie uzywa."""

    def __init__(self):
        from gpiozero import Motor
        self.kola = [Motor(forward=f, backward=b, enable=e, pwm=True) for f, b, e in PINY]
        self.moc_kol = (0.0, 0.0, 0.0, 0.0)
        self.balans = {"przod": 0.0, "tyl": 0.0}

    def balans_kierunku(self, przod, lewo):
        """Balans dla kierunku jazdy (przod, lewo): z kalibracji przy jezdzie wzdluz osi przod-tyl, inaczej 0."""
        if przod * przod + lewo * lewo < 1e-12:
            return 0.0
        kat = abs(math.degrees(math.atan2(lewo, przod)))
        if kat <= KAT_OSI:
            return self.balans["przod"]
        if kat >= 180.0 - KAT_OSI:
            return self.balans["tyl"]
        return 0.0

    def ustaw(self, przod=0.0, lewo=0.0, obrot_ccw=0.0, moc=0.5):
        prawo, cw = -lewo, -obrot_ccw
        v = [przod + prawo, przod - prawo, przod - prawo, przod + prawo]
        m = max(abs(x) for x in v)
        v = [moc * x / m * k for x, k in zip(v, KOR)] if m > 1e-9 else [0.0] * 4
        b = self.balans_kierunku(przod, lewo)
        v = [v[0] * (1 + b), v[1] * (1 - b), v[2] * (1 + b), v[3] * (1 - b)]     # kola fl, fr, rl, rr
        v = [v[0] + cw, v[1] - cw, v[2] + cw, v[3] - cw]
        wynik = []
        for kolo, x in zip(self.kola, v):
            x = max(-1.0, min(1.0, x))
            kolo.value = x
            wynik.append(x)
        self.moc_kol = tuple(wynik)
        return self.moc_kol

    def stop(self):
        for kolo in self.kola:
            kolo.stop()
        self.moc_kol = (0.0, 0.0, 0.0, 0.0)

    def zamknij(self):
        self.stop()
        for kolo in self.kola:
            kolo.close()


class Zyroskop(threading.Thread):
    """Odczyt osi Z zyroskopu ok. 100 razy/s i calkowanie kursu [st.]. Na postoju (postoj = True)
    offset jest powoli doprecyzowywany, bo zmienia sie z temperatura."""

    def __init__(self):
        super().__init__(daemon=True)
        from smbus2 import SMBus
        self.bus = SMBus(BUS)
        if self.bus.read_byte_data(ADRES_IMU, 0x0F) != 0x6C:
            raise RuntimeError("IMU: nieprawidlowy WHO_AM_I - sprawdz polaczenia LSM6DSOX.")
        self.bus.write_byte_data(ADRES_IMU, 0x12, 0x44)    # CTRL3_C: BDU, auto-inkrementacja adresu
        self.bus.write_byte_data(ADRES_IMU, 0x11, 0x40)    # CTRL2_G: 104 Hz, +-250 dps
        self.lock = threading.Lock()
        self.bias = 0.0             # [st./s]
        self.yaw = 0.0              # [st.]
        self.t_odczytu = None
        self.postoj = False
        self.t_postoju = 0.0
        self.blad = None
        self.bledy_i2c = 0
        self.koniec = threading.Event()
        self._kal = None            # [suma, n] w trakcie kalibracji
        self.zapis_t, self.zapis_gz, self.zapis_yaw = array("d"), array("f"), array("f")

    def _gz(self):
        d = self.bus.read_i2c_block_data(ADRES_IMU, 0x22, 6)
        v = (d[5] << 8) | d[4]
        v = v - 65536 if v & 0x8000 else v
        return v * MDPS_NA_LSB / 1000

    def run(self):
        t_prev = czas()
        while not self.koniec.is_set():
            try:
                gz = self._gz()
            except OSError as e:            # pojedyncze bledy I2C zdarzaja sie przy zakloceniach od silnikow
                self.bledy_i2c += 1
                if self.bledy_i2c > 50:
                    self.blad = e
                    break
                czekaj(0.01)
                continue
            t = czas()
            with self.lock:
                if self._kal is not None:
                    self._kal[0] += gz
                    self._kal[1] += 1
                w = gz - self.bias
                if self.postoj and t - self.t_postoju > 0.3 and abs(w) < 0.5:
                    self.bias += (t - t_prev) / 3.0 * w        # srednia kroczaca, stala czasowa 3 s
                    w = gz - self.bias
                self.yaw += w * (t - t_prev)
                self.t_odczytu = t
                self.zapis_t.append(t)
                self.zapis_gz.append(gz)
                self.zapis_yaw.append(self.yaw)
            t_prev = t
            czekaj(OKRES_ZYRO)
        try:
            self.bus.close()
        except OSError:
            pass

    def kalibruj(self, czas_s):
        """Sredni odczyt na postoju = offset; kurs zerowany. Robot musi stac."""
        with self.lock:
            self._kal = [0.0, 0]
        czekaj(czas_s)
        with self.lock:
            suma, n = self._kal
            self._kal = None
            if n < 10:
                raise RuntimeError("Zyroskop nie odpowiada (za malo odczytow przy kalibracji).")
            self.bias = suma / n
            self.yaw = 0.0
        return self.bias

    def ustaw_postoj(self, postoj):
        with self.lock:
            if postoj and not self.postoj:
                self.t_postoju = czas()
            self.postoj = postoj

    def kurs(self):
        with self.lock:
            return self.yaw

    def swiezy(self, maks_wiek=0.5):
        return self.blad is None and self.t_odczytu is not None and czas() - self.t_odczytu < maks_wiek


class Lidar(threading.Thread):
    """Czyta lidar w tle i zapisuje kazdy wazny pomiar z czasem: t [s], kat [st.], odleglosc [m],
    jakosc, numer obrotu. Pomiary niewazne (odleglosc 0) sa pomijane. Po bledzie transmisji lidar jest
    restartowany (najwyzej MAX_RESTARTOW razy)."""

    MAX_RESTARTOW = 10

    def __init__(self, port=PORT_LIDARU):
        super().__init__(daemon=True)
        self.port = port
        self.t, self.kat, self.odl = array("d"), array("f"), array("f")
        self.jakosc, self.nr = array("B"), array("I")
        self.nr_obrotu = 0
        self.t_pomiaru = None       # czas ostatniego pomiaru (takze niewaznego)
        self.blad = None
        self.restarty = 0
        self.gotowy = threading.Event()
        self.koniec = threading.Event()

    def run(self):
        from rplidar import RPLidar, RPLidarException
        lidar = None
        try:
            lidar = RPLidar(self.port)
            while not self.koniec.is_set():
                try:
                    self._czytaj(lidar)
                    break
                except (RPLidarException, ValueError) as e:      # zaklocona transmisja: restart pomiarow
                    self.restarty += 1
                    if self.restarty > self.MAX_RESTARTOW:
                        raise
                    print(f"Lidar: {e} - restart pomiarow ({self.restarty}).")
                    lidar.stop()
                    lidar.clean_input()
                    czekaj(0.3)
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
        for nowy_obrot, jakosc, kat, odl_mm in lidar.iter_measures():
            t = czas()
            if self.koniec.is_set():
                return
            if nowy_obrot:
                self.nr_obrotu += 1
                if self.nr_obrotu >= 3:          # pierwszy obrot bywa niepelny
                    self.gotowy.set()
            self.t_pomiaru = t
            if odl_mm <= 0:
                continue
            self.t.append(t)                     # kolejnosc ma znaczenie: nr na koncu (patrz liczba())
            self.kat.append(kat)
            self.odl.append(odl_mm / 1000)
            self.jakosc.append(min(255, int(jakosc)))
            self.nr.append(self.nr_obrotu)

    def liczba(self):
        """Liczba zapisanych pomiarow (wszystkie tablice maja co najmniej tyle elementow)."""
        return len(self.nr)

    def pomiary(self, i0, i1=None):
        """Pomiary o indeksach [i0, i1): (t, kat, odl) jako tablice numpy."""
        i1 = self.liczba() if i1 is None else i1
        return (np.array(self.t[i0:i1]), np.array(self.kat[i0:i1], dtype=float),
                np.array(self.odl[i0:i1], dtype=float))

    def od_czasu(self, t0):
        """Pomiary od chwili t0 do teraz w ukladzie robota: (t, x, y)."""
        n = self.liczba()
        i0 = bisect.bisect_left(self.t, t0, max(0, n - 4000), n)
        t, kat, odl = self.pomiary(i0, n)
        x, y = do_ukladu_robota(kat, odl)
        return t, x, y

    def wiek(self):
        """Ile sekund temu przyszedl ostatni pomiar (takze niewazny); inf, gdy jeszcze zadnego nie bylo."""
        return float("inf") if self.t_pomiaru is None else czas() - self.t_pomiaru

    def swiezy(self, maks_wiek=0.5):
        return self.blad is None and self.t_pomiaru is not None and czas() - self.t_pomiaru < maks_wiek
