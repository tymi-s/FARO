from gpiozero import Motor
from time import sleep

pp = Motor(forward=13, backward=19, enable=22, pwm=True)  # przednie prawe
pl = Motor(forward=6,  backward=5,  enable=11, pwm=True)  # przednie lewe
tp = Motor(forward=20, backward=16, enable=23, pwm=True)  # tylne prawe
tl = Motor(forward=8,  backward=7,  enable=12, pwm=True)  # tylne lewe

try:
    print("1) przednie lewe + tylne prawe")
    pl.forward(0.5); tp.forward(0.5)
    sleep(1.5)
    pl.stop(); tp.stop()
    sleep(2)

    print("2) przednie prawe + tylne lewe")
    pp.forward(0.5); tl.forward(0.5)
    sleep(1.5)
    pp.stop(); tl.stop()
finally:
    for m in (pp, pl, tp, tl):
        m.stop()
