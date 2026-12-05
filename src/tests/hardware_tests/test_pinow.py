#!/usr/bin/env python3
"""sprawdzenie_pinow_pi.py – diagnostyka pinów robota FARO (silniki NIE ruszają)."""
import os
import re
import subprocess

# (GPIO, pin fizyczny, opis, czy pin włączający EN)
PINY = [
    (5,  29, "przód IN1", False),
    (6,  31, "przód IN2", False),
    (11, 23, "przód ENA", True),
    (13, 33, "przód IN3", False),
    (19, 35, "przód IN4", False),
    (26, 37, "przód ENB", True),
    (7,  26, "tył   IN1", False),
    (8,  24, "tył   IN2", False),
    (12, 32, "tył   ENA", True),
    (16, 36, "tył   IN3", False),
    (20, 38, "tył   IN4", False),
    (25, 22, "tył   ENB", True),
]
USZKODZONE = {21: 40}  # GPIO21 / pin 40 – spalony, nie używać


def sh(cmd):
    return subprocess.run(cmd, shell=True, capture_output=True, text=True).stdout.strip()


def poziom(gpio):
    """Zwraca 'hi' albo 'lo' na podstawie pinctrl get."""
    m = re.search(r"\|\s*(hi|lo)", sh(f"pinctrl get {gpio}"))
    return m.group(1) if m else "?"


def naglowek(tekst):
    print(f"\n=== {tekst} ===")


print("Diagnostyka pinów FARO – silniki nie zostaną uruchomione.")
input("Dla pewności wyjmij akumulator silników i naciśnij Enter...")

# 1. Czy coś trzyma piny
naglowek("1. Procesy Pythona (mogą blokować piny)")
moj_pid = str(os.getpid())
inne = [l for l in sh("pgrep -af python").splitlines()
        if not l.startswith(moj_pid) and "pgrep" not in l]
if inne:
    print("UWAGA – działają inne skrypty, zamknij je (Ctrl+C albo kill -9 PID):")
    for l in inne:
        print("   ", l)
else:
    print("OK – nic nie blokuje pinów")

# 2. Stan Raspberry
naglowek("2. Stan Raspberry Pi")
print("Temperatura:", sh("vcgencmd measure_temp"))
thr = sh("vcgencmd get_throttled")
print("Zasilanie:  ", thr, "→ OK" if thr.endswith("0x0") else "→ UWAGA: było podnapięcie lub przegrzanie")
spi = sh("ls /dev/spidev* 2>/dev/null")
print("SPI:        ", "wyłączone → OK" if not spi else f"WŁĄCZONE ({spi}) – piny 23, 24, 26 mogą nie działać")

# 3. Piny włączające przed testem
naglowek("3. Piny włączające ENA/ENB – muszą być 'lo'")
for gpio, fiz, opis, en in PINY:
    if en:
        p = poziom(gpio)
        print(f"  GPIO{gpio:<3} pin {fiz:<3} {opis}: {p}  "
              f"{'OK' if p == 'lo' else '← UWAGA: silnik może ruszyć po włożeniu akumulatora!'}")

# Bezpieczny stan wyjściowy: wszystkie piny jako wejścia ściągnięte do masy
for gpio, *_ in PINY:
    sh(f"pinctrl set {gpio} ip pd")

# 4. Test podciągania
naglowek("4. Test pinów (pull-up → powinno być hi, pull-down → lo)")
problemy = 0
for gpio, fiz, opis, en in PINY:
    sh(f"pinctrl set {gpio} ip pu"); gora = poziom(gpio)
    sh(f"pinctrl set {gpio} ip pd"); dol = poziom(gpio)
    if gora == "hi" and dol == "lo":
        wynik = "OK"
    elif gora == "lo" and dol == "lo" and "ENB" in opis:
        wynik = "OK* (ENB na L298N ma rezystor do masy – to normalne)"
    elif gora == "lo" and dol == "lo":
        problemy += 1
        wynik = ("trzymany nisko – odłącz kabel i sprawdź ponownie" if en else
                 "trzymany nisko – uszkodzony pin albo zwarcie do masy")
    elif gora == "hi" and dol == "hi":
        problemy += 1
        wynik = "trzymany WYSOKO – sprawdź, czy kabel nie dotyka 3,3 V / 5 V!"
    else:
        problemy += 1
        wynik = "dziwny odczyt – sprawdź połączenie"
    print(f"  GPIO{gpio:<3} pin {fiz:<3} {opis}: up={gora} down={dol}  {wynik}")

for gpio, fiz in USZKODZONE.items():
    print(f"  GPIO{gpio:<3} pin {fiz:<3} USZKODZONY – nic do niego nie podłączaj")

naglowek("Podsumowanie")
print("Wszystkie piny OK." if problemy == 0 else f"Piny do sprawdzenia: {problemy}")
print("Piny zostawione jako wejścia ściągnięte do masy – silniki nie ruszą po włożeniu akumulatora.")
