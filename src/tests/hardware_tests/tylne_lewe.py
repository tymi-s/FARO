from gpiozero import Motor
from time import sleep

m = Motor(backward=16, forward=20, enable=23, pwm=True)  # IN3, IN4, ENB
m.forward(0.5)
sleep(2)
m.stop()
