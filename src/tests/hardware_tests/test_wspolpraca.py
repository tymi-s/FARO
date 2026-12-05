"""Test wspolpracy napedu, IMU i lidaru.

Robot jedzie do przodu (maks. CZAS_JAZDY s, na MOC), a w tym czasie:
  - zyroskop LSM6DSOX liczy zmiane kata (czy robot jedzie prosto),
  - lidar RPLIDAR A1M8 mierzy odleglosc do przeszkody z przodu i zatrzymuje robota przed nia.
Na koncu porownuje droge z lidaru z kursem z zyroskopu i sprawdza zasilanie (get_throttled).

Uwaga: robot jedzie naprawde. Postaw go na podlodze, ok. 1 m przed sciana, zwroconego przodem do niej.
Zanim ruszy, skrypt pyta o potwierdzenie (Enter). Ctrl+C zatrzymuje silniki.
KAT_PRZODU to kat lidaru (0-360), w ktorym jest przod robota. Sprawdz go przy pierwszym uruchomieniu:
skrypt wypisuje kat najblizszego obiektu przed ruszeniem.
Wymaga grupy zaleznosci robot: uv sync --group robot
"""
import csv
import math
import subprocess
import threading
from time import monotonic, sleep

from gpiozero import Motor
from rplidar import RPLidar
from smbus2 import SMBus

# ---- ustawienia ----
MOC = 0.5                  # moc silnikow (0-1)
CZAS_JAZDY = 2.0           # maksymalny czas jazdy [s]
KAT_PRZODU = 180.0         # kat lidaru wskazujacy przod robota [stopnie] (zmierzone: lidar zamontowany "do tylu")
POLOWA_SEKTORA = 20.0      # sektor przodu: KAT_PRZODU +- ta wartosc [stopnie]
DYSTANS_STOP = 0.40        # zatrzymaj, gdy z przodu jest blizej niz tyle [m] (od srodka lidaru)
PORT_LIDARU = "/dev/ttyUSB0"
PLIK_LOGU = "wspolpraca_log.csv"

# ---- silniki (piny BCM: forward, backward, enable) ----
fl = Motor(forward=6,  backward=5,  enable=11, pwm=True)  # przednie lewe
fr = Motor(forward=13, backward=19, enable=22, pwm=True)  # przednie prawe
rl = Motor(forward=20, backward=16, enable=23, pwm=True)  # tylne lewe
rr = Motor(forward=8,  backward=7,  enable=12, pwm=True)  # tylne prawe
KOLA = (fl, fr, rl, rr)

# korekta mocy kol (fl, fr, rl, rr): lewe wolniejsze od prawych => robot skreca w lewo => lewe +, prawe -
KOR = (1.05, 0.95, 1.05, 0.95)

# ---- IMU LSM6DSOX ----
BUS, ADRES = 1, 0x6A
MDPS_NA_LSB = 8.75         # zyroskop +-250 dps


def stop():
    for k in KOLA:
        k.stop()


def throttled():
    try:
        return subprocess.check_output(["vcgencmd", "get_throttled"], text=True).strip()
    except (OSError, subprocess.CalledProcessError):
        return "get_throttled niedostepne"


def roznica_kata(a, b):
    return abs((a - b + 180) % 360 - 180)


def gyro_z(bus):
    d = bus.read_i2c_block_data(ADRES, 0x22, 6)
    v = (d[5] << 8) | d[4]
    v = v - 65536 if v & 0x8000 else v
    return v * MDPS_NA_LSB / 1000       # [dps]


def srednii_kat(katy):
    """Srednia kolowa katow [stopnie]."""
    sx = sum(math.cos(math.radians(k)) for k in katy)
    sy = sum(math.sin(math.radians(k)) for k in katy)
    return math.degrees(math.atan2(sy, sx)) % 360


def kierunek_ruchu(przed, po, prog=0.20):
    """Z porownania map przed/po jazdy: katy, w ktorych odleglosc malala (kierunek jazdy) i rosla (tyl)."""
    zmiany = {b: po[b] - przed[b] for b in set(przed) & set(po)}
    mniej = [b for b, z in zmiany.items() if z <= -prog]
    wiecej = [b for b, z in zmiany.items() if z >= prog]
    return (srednii_kat(mniej) if mniej else None, len(mniej),
            srednii_kat(wiecej) if wiecej else None, len(wiecej))


class WatekLidaru(threading.Thread):
    """Czyta skany w tle. Watek sam otwiera i zamyka lidar."""

    def __init__(self):
        super().__init__(daemon=True)
        self.przod = None            # najblizszy punkt w sektorze przodu [m]
        self.najblizszy = None       # (kat, odleglosc [m]) najblizszego punktu w calym skanie
        self.czas_skanu = None
        self.mapa = {}               # stopien (0-359) -> najmniejsza odleglosc [m] w ostatnim skanie
        self.blad = None
        self.gotowy = threading.Event()
        self.koniec = threading.Event()

    def run(self):
        lidar = None
        try:
            lidar = RPLidar(PORT_LIDARU)
            for skan in lidar.iter_scans():
                punkty = [(kat, dyst / 1000) for _, kat, dyst in skan if dyst > 0]
                mapa = {}
                for kat, d in punkty:
                    b = int(kat) % 360
                    mapa[b] = min(d, mapa.get(b, d))
                self.mapa = mapa
                if punkty:
                    self.najblizszy = min(punkty, key=lambda p: p[1])
                    sektor = [d for k, d in punkty if roznica_kata(k, KAT_PRZODU) <= POLOWA_SEKTORA]
                    self.przod = min(sektor) if sektor else None
                self.czas_skanu = monotonic()
                self.gotowy.set()
                if self.koniec.is_set():
                    break
        except Exception as e:          # blad lidaru ma zatrzymac robota, wiec go zapamietujemy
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


def main():
    print("Przed startem:", throttled())
    lidar = WatekLidaru()
    lidar.start()
    try:
        with SMBus(BUS) as bus:
            if bus.read_byte_data(ADRES, 0x0F) != 0x6C:
                raise SystemExit("IMU: nieprawidlowy WHO_AM_I - sprawdz polaczenia.")
            bus.write_byte_data(ADRES, 0x12, 0x44)
            bus.write_byte_data(ADRES, 0x11, 0x40)      # zyroskop 104 Hz, +-250 dps
            sleep(0.2)

            if not lidar.gotowy.wait(10) or lidar.blad:
                raise SystemExit(f"Lidar nie odpowiada: {lidar.blad}")

            print("Kalibracja zyroskopu 2 s (robot stoi)...")
            suma, n, t_end = 0.0, 0, monotonic() + 2.0
            while monotonic() < t_end:
                suma += gyro_z(bus)
                n += 1
                sleep(0.01)
            bias = suma / n

            if lidar.najblizszy:
                kat, dyst = lidar.najblizszy
                print(f"Najblizszy obiekt: {dyst:.2f} m pod katem lidaru {kat:.0f} stopni.")
            print(f"Przod robota ustawiony na {KAT_PRZODU:.0f} stopni, odleglosc z przodu: "
                  f"{'brak odczytu' if lidar.przod is None else f'{lidar.przod:.2f} m'}")
            przod_start = lidar.przod
            if przod_start is None:
                raise SystemExit("Brak odczytu z przodu - ustaw robota przed sciana albo popraw KAT_PRZODU.")
            if przod_start < DYSTANS_STOP + 0.30:
                raise SystemExit(f"Za blisko przeszkody ({przod_start:.2f} m) - odsun robota.")
            input("Enter = jedz (Ctrl+C = przerwij): ")
            mapa_start = dict(lidar.mapa)

            dane = []
            powod = f"uplynal czas {CZAS_JAZDY:.1f} s"
            yaw = 0.0
            t0 = t_prev = monotonic()
            try:
                for k, kor in zip(KOLA, KOR):
                    k.value = min(1.0, MOC * kor)
                while True:
                    t = monotonic()
                    yaw += (gyro_z(bus) - bias) * (t - t_prev)
                    t_prev = t
                    przod = lidar.przod
                    dane.append((t - t0, yaw, przod))
                    if lidar.blad:
                        powod = f"blad lidaru: {lidar.blad}"
                        break
                    if t - lidar.czas_skanu > 1.0:
                        powod = "lidar nie daje nowych skanow"
                        break
                    if przod is not None and przod < DYSTANS_STOP:
                        powod = f"przeszkoda {przod:.2f} m < {DYSTANS_STOP:.2f} m"
                        break
                    if t - t0 >= CZAS_JAZDY:
                        break
                    sleep(0.02)
            finally:
                stop()
            print("W trakcie jazdy:", throttled())
            print("Powod zatrzymania:", powod)

            sleep(1.0)                                  # chwila na ustalenie sie odczytu lidaru
            przod_koniec = lidar.przod
            mapa_koniec = dict(lidar.mapa)
            kat_mniej, n_mniej, kat_wiecej, n_wiecej = kierunek_ruchu(mapa_start, mapa_koniec)
            if kat_mniej is not None:
                print(f"Odleglosc MALALA w kierunku lidaru ok. {kat_mniej:.0f} stopni ({n_mniej} punktow) "
                      f"- tam jest przod robota (wpisz to w KAT_PRZODU)")
            if kat_wiecej is not None:
                print(f"Odleglosc ROSLA w kierunku lidaru ok. {kat_wiecej:.0f} stopni ({n_wiecej} punktow) - tam jest tyl")
            if kat_mniej is None and kat_wiecej is None:
                print("Brak wyraznych zmian odleglosci - kierunku jazdy nie da sie okreslic.")
            print(f"Czas jazdy:             {dane[-1][0]:.2f} s")
            print(f"Zmiana kursu (zyro):    {yaw:+.1f} stopni (+ = przeciwnie do wskazowek zegara)")
            if przod_koniec is not None:
                print(f"Odleglosc z przodu:     {przod_start:.2f} m -> {przod_koniec:.2f} m "
                      f"(przejechano {przod_start - przod_koniec:.2f} m)")
            else:
                print("Odleglosc z przodu na koncu: brak odczytu")

            with open(PLIK_LOGU, "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(["t_s", "yaw_deg", "przod_m"])
                w.writerows(dane)
            print("Zapisano:", PLIK_LOGU)
    finally:
        stop()
        lidar.koniec.set()
        lidar.join(timeout=5)
        print("Po zakonczeniu:", throttled())


if __name__ == "__main__":
    main()
