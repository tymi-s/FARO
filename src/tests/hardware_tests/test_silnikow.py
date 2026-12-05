#!/usr/bin/env python3
"""test_silnikow.py – sprawdzenie silników FARO. KOŁA MUSZĄ WISIEĆ W POWIETRZU."""
import subprocess
from time import sleep
from gpiozero import Motor

PREDKOSC = 0.6   # 0.0–1.0
CZAS = 1.0       # sekundy jazdy w każdą stronę

# nazwa: (IN "do przodu", IN "do tyłu", EN, odwroc) – numery GPIO, nie fizyczne
SILNIKI = {
    "przod_A": (5, 6, 11, False),    # piny fizyczne 29, 31, 23
    "przod_B": (13, 19, 26, False),  # piny fizyczne 33, 35, 37
    "tyl_A":   (7, 8, 12, True),     # piny fizyczne 26, 24, 32
    "tyl_B":   (16, 20, 25, True),   # piny fizyczne 36, 38, 22
}
WSZYSTKIE_PINY = [p for f, b, e, _ in SILNIKI.values() for p in (f, b, e)]


def bezpieczny_stan():
    """Wszystkie piny silników jako wejścia ściągnięte do masy – nic nie ruszy."""
    for p in WSZYSTKIE_PINY:
        subprocess.run(["pinctrl", "set", str(p), "ip", "pd"], check=False)


def stop_wszystkie():
    for m, _ in silniki.values():
        m.stop()


silniki = {}
try:
    for nazwa, (f, b, e, odw) in SILNIKI.items():
        silniki[nazwa] = (Motor(forward=f, backward=b, enable=e, pwm=True), odw)
    stop_wszystkie()

    print("Koła w powietrzu? Akumulator włożony? Ctrl+C przerywa w każdej chwili.")

    # ETAP 1 – każdy silnik osobno
    print("\n=== ETAP 1: każdy silnik osobno ===")
    for nazwa, (m, _) in silniki.items():
        input(f"\n[{nazwa}] Enter = 1 s do przodu, potem 1 s do tyłu ")
        m.forward(PREDKOSC); sleep(CZAS); m.stop()
        sleep(0.5)
        m.backward(PREDKOSC); sleep(CZAS); m.stop()
        print(f"[{nazwa}] zapisz: które to koło i czy kręciło się w obie strony")

    # ETAP 2 – wszystkie razem (z uwzględnieniem odwróconych silników)
    input("\n=== ETAP 2: wszystkie razem === Enter = start, Ctrl+C = pomiń ")
    for kierunek, napis in ((+1, "do przodu"), (-1, "do tyłu")):
        print(f"Wszystkie {napis}...")
        for m, odw in silniki.values():
            k = -kierunek if odw else kierunek
            m.forward(PREDKOSC) if k > 0 else m.backward(PREDKOSC)
        sleep(CZAS)
        stop_wszystkie()
        sleep(0.5)
    print("\nKoniec testu.")

except KeyboardInterrupt:
    print("\nPrzerwano.")
finally:
    for m, _ in silniki.values():
        m.stop()
        m.close()
    bezpieczny_stan()
    print("Silniki zatrzymane, piny w stanie bezpiecznym.")
