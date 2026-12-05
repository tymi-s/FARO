from gpiozero import Motor
from time import sleep

m = Motor(backward=7, forward=8, enable=12, pwm=True)  # IN1, IN2, ENA
m.forward(0.5)
sleep(2)
m.stop()
