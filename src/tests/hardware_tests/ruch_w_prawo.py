from gpiozero import Motor
from time import sleep

MOC = 0.5
CZAS = 1.5
STRONA = 1   # 1 = w prawo, -1 = w lewo

przednie_lewe  = Motor(forward=6,  backward=5,  enable=11, pwm=True)
przednie_prawe = Motor(forward=13, backward=19, enable=22, pwm=True)
tylne_lewe     = Motor(forward=20, backward=16, enable=23, pwm=True)  # kanał B tylnego sterownika
tylne_prawe    = Motor(forward=8,  backward=7,  enable=12, pwm=True)  # kanał A tylnego sterownika

kola = [przednie_lewe, przednie_prawe, tylne_lewe, tylne_prawe]

try:
    przednie_lewe.value  =  STRONA * MOC
    przednie_prawe.value = -STRONA * MOC
    tylne_lewe.value     = -STRONA * MOC
    tylne_prawe.value    =  STRONA * MOC
    sleep(CZAS)
finally:
    for k in kola:
        k.stop()
