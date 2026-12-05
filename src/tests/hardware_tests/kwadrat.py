from gpiozero import Motor
from time import sleep

MOC = 0.5              # moc bazowa (0-1)
CZAS_BOK = 2.0         # czas jazdy w bok [s]
CZAS_PRZOD = 2.0       # czas jazdy do przodu/tyłu [s]
KAT_OBROTU = 360       # kąt obrotu na końcu [stopnie]
CZAS_NA_STOPIEN = 3.83 / 360   # zmierzone: 3,83 s dało około 360°

fl = Motor(forward=6,  backward=5,  enable=11, pwm=True)  # przednie lewe
fr = Motor(forward=13, backward=19, enable=22, pwm=True)  # przednie prawe
rl = Motor(forward=20, backward=16, enable=23, pwm=True)  # tylne lewe
rr = Motor(forward=8,  backward=7,  enable=12, pwm=True)  # tylne prawe
KOLA = (fl, fr, rl, rr)

KOR = (1.00, 1.00, 1.00, 1.00)  # korekty mocy kół (fl, fr, rl, rr)


def stop():
    for k in KOLA:
        k.stop()


def jedz(przod=0.0, prawo=0.0, obrot=0.0, czas=1.0):
    """przod>0 do przodu, prawo>0 w prawo, obrot>0 zgodnie z ruchem wskazówek zegara."""
    v = [
        przod + prawo + obrot,  # fl
        przod - prawo - obrot,  # fr
        przod - prawo + obrot,  # rl
        przod + prawo - obrot,  # rr
    ]
    m = max(1.0, max(abs(x) for x in v))
    for k, x, kor in zip(KOLA, v, KOR):
        k.value = max(-1.0, min(1.0, MOC * kor * x / m))
    sleep(czas)
    stop()


try:
    jedz(przod=1,  czas=CZAS_PRZOD)                       # do przodu
    sleep(0.5)
    jedz(prawo=-1, czas=CZAS_BOK)                         # w lewo
    sleep(0.5)
    jedz(przod=-1, czas=CZAS_PRZOD)                       # do tyłu
    sleep(0.5)
    jedz(prawo=1,  czas=CZAS_BOK)                         # w prawo
    sleep(0.5)
    jedz(obrot=1,  czas=KAT_OBROTU * CZAS_NA_STOPIEN)     # obrót o 180°
finally:
    stop()
