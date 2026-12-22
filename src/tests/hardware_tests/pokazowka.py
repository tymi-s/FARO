"""Pokazowka: robot jedzie 2 s do przodu, 2 s do tylu, 2 s w prawo, 2 s w lewo, potem obraca sie o 360 stopni.

Uruchomienie na Raspberry Pi:  python3 tests/hardware_tests/pokazowka.py
Przerwanie: Ctrl+C (kola sie zatrzymuja). Robot potrzebuje wolnego miejsca ok. 1 m w kazda strone.
"""
from gpiozero import Motor
from time import monotonic, sleep

MOC = 0.5   # moc bazowa (0-1)

# piny BCM: forward, backward, enable
fl = Motor(forward=6,  backward=5,  enable=11, pwm=True)  # przednie lewe
fr = Motor(forward=13, backward=19, enable=22, pwm=True)  # przednie prawe
rl = Motor(forward=20, backward=16, enable=23, pwm=True)  # tylne lewe
rr = Motor(forward=8,  backward=7,  enable=12, pwm=True)  # tylne prawe
KOLA = (fl, fr, rl, rr)

# korekta mocy kol (fl, fr, rl, rr), taka sama jak w mapowanie/robot.py (wyznaczona w test_wspolpraca.py):
# lewe kola sa wolniejsze od prawych, wiec lewe dostaja wiecej mocy, a prawe mniej
KOR = (1.05, 0.95, 1.05, 0.95)
ROZPED = 0.15   # [s] narastanie mocy na poczatku jazdy (mniej poslizgu kol), jak w mapowanie/eksploracja.py

CZAS_RUCHU = 2.0                # [s] kazdy z czterech kierunkow
PAUZA = 0.5                     # [s] postoj miedzy ruchami
KAT = 360                       # [stopnie] obrot na koncu
CZAS_NA_STOPIEN = 3.83 / 360    # zmierzone: 3,83 s dalo ok. 360 stopni (test_obrot_360.py)
START_ZA = 3.0                  # [s] czas na odsuniecie rak przed startem


def stop():
    for k in KOLA:
        k.stop()


def jedz(przod=0.0, prawo=0.0, obrot=0.0, czas=1.0):
    """przod>0 do przodu, prawo>0 w prawo, obrot>0 zgodnie z ruchem wskazowek zegara.
    Jak w mapowanie/robot.py (Naped.ustaw) i eksploracja.py: jazda (przod, prawo) ma korekte KOR i plynny
    rozped mocy (ROZPED), a obrot w miejscu dostaje moc bez korekty i bez rozpedu."""
    jazda = [przod + prawo, przod - prawo, przod - prawo, przod + prawo]  # fl, fr, rl, rr
    m = max(abs(x) for x in jazda)
    rot = [obrot, -obrot, obrot, -obrot]
    t0 = monotonic()
    while True:
        el = monotonic() - t0
        if el >= czas:
            break
        rozped = 0.4 + 0.6 * min(1.0, el / ROZPED)
        for k, j, r, kor in zip(KOLA, jazda, rot, KOR):
            v = MOC * rozped * kor * j / m if m > 1e-9 else 0.0
            k.value = max(-1.0, min(1.0, v + MOC * r))
        sleep(0.02)
    stop()


def pokazowka():
    print("Pokazowka startuje za %.0f s (Ctrl+C przerywa)" % START_ZA)
    sleep(START_ZA)
    print("do przodu");  jedz(przod=1, czas=CZAS_RUCHU);  sleep(PAUZA)
    print("do tylu");    jedz(przod=-1, czas=CZAS_RUCHU); sleep(PAUZA)
    print("w prawo");    jedz(prawo=1, czas=CZAS_RUCHU);  sleep(PAUZA)
    print("w lewo");     jedz(prawo=-1, czas=CZAS_RUCHU); sleep(PAUZA)
    print("obrot o %d stopni" % KAT)
    jedz(obrot=1, czas=KAT * CZAS_NA_STOPIEN)
    print("koniec")


if __name__ == "__main__":
    try:
        pokazowka()
    finally:
        stop()
