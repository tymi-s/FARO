from gpiozero import Motor
from time import sleep

m=Motor(forward=13, backward=19, enable=22, pwm=True)
m.forward(0.6)
sleep(2)
m.stop()
