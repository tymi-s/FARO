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


"""Test 3: jazda po kwadracie bez obracania sie: przod, lewo, tyl, prawo."""
CZAS_PRZOD = 2.0
CZAS_BOK = 2.0

try:
    jedz(przod=1, czas=CZAS_PRZOD)    # do przodu
    sleep(0.5)
    jedz(prawo=-1, czas=CZAS_BOK)     # w lewo
    sleep(0.5)
    jedz(przod=-1, czas=CZAS_PRZOD)   # do tylu
    sleep(0.5)
    jedz(prawo=1, czas=CZAS_BOK)      # w prawo
finally:
    stop()
