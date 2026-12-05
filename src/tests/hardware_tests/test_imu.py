"""Test IMU LSM6DSOX (I2C, adres 0x6A): odczyt przyspieszenia i zyroskopu oraz kat obrotu.

Robot stoi nieruchomo podczas kalibracji (2 s). Potem przez 20 s mozna obracac go recznie
wokol osi pionowej: kat "yaw" powinien rosnac w przyblizeniu zgodnie z faktycznym obrotem.
Dodatni obrot to obrot przeciwnie do ruchu wskazowek zegara patrzac z gory (os Z skierowana w gore).
Wymaga grupy zaleznosci robot: uv sync --group robot
"""
from time import sleep, monotonic
from smbus2 import SMBus

BUS = 1
ADRES = 0x6A            # 0x6B, jesli pin DO ma stan wysoki
WHO_AM_I = 0x0F         # wartosc dla LSM6DSOX: 0x6C
CTRL1_XL = 0x10
CTRL2_G = 0x11
CTRL3_C = 0x12
OUTX_L_G = 0x22         # 6 bajtow zyroskopu, zaraz po nich 6 bajtow akcelerometru (0x28)

MDPS_NA_LSB = 8.75      # zyroskop +-250 dps [mdps/LSB]
MG_NA_LSB = 0.061       # akcelerometr +-2 g [mg/LSB]
CZAS_KALIBRACJI = 2.0   # [s]
CZAS_TESTU = 20.0       # [s]


def int16(lo, hi):
    v = (hi << 8) | lo
    return v - 65536 if v & 0x8000 else v


def czytaj(bus):
    d = bus.read_i2c_block_data(ADRES, OUTX_L_G, 12)
    gx, gy, gz = (int16(d[i], d[i + 1]) * MDPS_NA_LSB / 1000 for i in (0, 2, 4))   # [dps]
    ax, ay, az = (int16(d[i], d[i + 1]) * MG_NA_LSB / 1000 for i in (6, 8, 10))    # [g]
    return (ax, ay, az), (gx, gy, gz)


with SMBus(BUS) as bus:
    kto = bus.read_byte_data(ADRES, WHO_AM_I)
    print(f"WHO_AM_I = 0x{kto:02X} (oczekiwane 0x6C)")
    if kto != 0x6C:
        raise SystemExit("To nie jest LSM6DSOX - sprawdz adres i polaczenia.")

    bus.write_byte_data(ADRES, CTRL3_C, 0x44)   # BDU=1, auto-inkrementacja adresu
    bus.write_byte_data(ADRES, CTRL1_XL, 0x40)  # akcelerometr 104 Hz, +-2 g
    bus.write_byte_data(ADRES, CTRL2_G, 0x40)   # zyroskop 104 Hz, +-250 dps
    sleep(0.2)

    print(f"Kalibracja zyroskopu {CZAS_KALIBRACJI:.0f} s - nie ruszaj robotem...")
    suma, n = 0.0, 0
    t_end = monotonic() + CZAS_KALIBRACJI
    while monotonic() < t_end:
        suma += czytaj(bus)[1][2]
        n += 1
        sleep(0.01)
    bias_z = suma / n
    print(f"Offset zyroskopu Z: {bias_z:+.3f} dps")

    print(f"Pomiar {CZAS_TESTU:.0f} s. Obracaj robot recznie wokol osi pionowej.")
    yaw = 0.0
    t_prev = monotonic()
    t_end = t_prev + CZAS_TESTU
    t_print = t_prev
    while monotonic() < t_end:
        t = monotonic()
        (ax, ay, az), (gx, gy, gz) = czytaj(bus)
        yaw += (gz - bias_z) * (t - t_prev)
        t_prev = t
        if t - t_print >= 0.25:
            t_print = t
            print(f"acc[g] x={ax:+.3f} y={ay:+.3f} z={az:+.3f} | gyro Z={gz - bias_z:+7.2f} dps | yaw={yaw:+8.1f} deg")
        sleep(0.01)
