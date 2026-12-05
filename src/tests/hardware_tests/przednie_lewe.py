from gpiozero import Motor
from time import sleep

m = Motor(forward=5, backward=6, enable=11, pwm=True)  # IN1, IN2, ENA
m.forward(0.5)
sleep(2)
m.stop()
