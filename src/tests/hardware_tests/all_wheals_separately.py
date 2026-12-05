from gpiozero import Motor
from time import sleep

MOC = 0.5       # moc (0-1)
CZAS = 2.0      # czas kręcenia każdym kołem [s]

kola = {
    "przednie lewe":  Motor(forward=6,  backward=5,  enable=11, pwm=True),
    "przednie prawe": Motor(forward=13, backward=19, enable=22, pwm=True),
    "tylne lewe":     Motor(forward=20, backward=16, enable=23, pwm=True),
    "tylne prawe":    Motor(forward=8,  backward=7,  enable=12, pwm=True),
}

try:
    for nazwa, m in kola.items():
        print("Kręci się:", nazwa)
        m.forward(MOC)
        sleep(CZAS)
        m.stop()
        sleep(0.5)
finally:
    for m in kola.values():
        m.stop()
