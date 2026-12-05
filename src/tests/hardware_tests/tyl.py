from gpiozero import Motor
from time import sleep

prawe = Motor(forward=20, backward=16, enable=23, pwm=True)  # IN4, IN3, ENB (kierunek odwrócony)
lewe  = Motor(backward=7, forward=8, enable=12, pwm=True)    # IN1, IN2, ENA

prawe.forward(0.5)
lewe.forward(0.5)
sleep(2)
prawe.stop()
lewe.stop()
