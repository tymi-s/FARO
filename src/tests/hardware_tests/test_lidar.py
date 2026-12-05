"""Test lidaru RPLIDAR A1M8 (adapter USB-UART, /dev/ttyUSB0): informacje, kilka pelnych skanow, statystyki.

Wypisuje tez vcgencmd get_throttled przed uruchomieniem silnika, w trakcie i po zakonczeniu,
zeby zobaczyc, czy praca lidaru powoduje spadek napiecia. Robot stoi, napedu nie uruchamia.
Wymaga grupy zaleznosci robot: uv sync --group robot
"""
import subprocess
from rplidar import RPLidar

PORT = "/dev/ttyUSB0"
LICZBA_SKANOW = 15          # przy ok. 5,5 obrotu na sekunde to ok. 3 s


def throttled():
    try:
        return subprocess.check_output(["vcgencmd", "get_throttled"], text=True).strip()
    except (OSError, subprocess.CalledProcessError):
        return "get_throttled niedostepne"


print("Przed startem:", throttled())
lidar = RPLidar(PORT)
try:
    print("Info:  ", lidar.get_info())
    print("Zdrowie:", lidar.get_health())    # oczekiwane: ('Good', 0)

    wszystkie = []
    for nr, skan in enumerate(lidar.iter_scans(), start=1):
        poprawne = [(kat, dyst) for _, kat, dyst in skan if dyst > 0]   # dystans w mm, 0 = pomiar niewazny
        wszystkie.append(len(poprawne))
        if poprawne:
            dmin = min(d for _, d in poprawne)
            dmax = max(d for _, d in poprawne)
            print(f"skan {nr:2d}: {len(skan):4d} pomiarow, {len(poprawne):4d} waznych, "
                  f"min {dmin / 1000:5.2f} m, max {dmax / 1000:5.2f} m")
        else:
            print(f"skan {nr:2d}: {len(skan):4d} pomiarow, zadnych waznych")
        if nr == 3:
            print("W trakcie pracy:", throttled())
        if nr >= LICZBA_SKANOW:
            break

    if wszystkie:
        print(f"Srednio waznych pomiarow na skan: {sum(wszystkie) / len(wszystkie):.0f}")
finally:
    lidar.stop()
    lidar.stop_motor()
    lidar.disconnect()
    print("Po zakonczeniu:", throttled())
