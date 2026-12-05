from gpiozero import Motor
from time import sleep

MOC = 0.4
CZAS = 2

przednie_prawe = Motor(forward=13, backward=19, enable=22, pwm=True)
przednie_lewe  = Motor(forward=6,  backward=5,  enable=11, pwm=True)
tylne_prawe    = Motor(forward=20, backward=16, enable=23, pwm=True)
tylne_lewe     = Motor(forward=8,  backward=7,  enable=12, pwm=True)

kola = [przednie_prawe, przednie_lewe, tylne_prawe, tylne_lewe]

try:
    for k in kola:
        k.forward(MOC)
    sleep(CZAS)
finally:
    for k in kola:
        k.stop()
