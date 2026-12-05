from gpiozero import Motor
from time import sleep

prawe = Motor(forward=13, backward=19, enable=22, pwm=True)  # IN3, IN4, ENB
lewe  = Motor(forward=5, backward=6, enable=11, pwm=True)    # IN1, IN2, ENA

prawe.forward(0.6)
lewe.backward(0.6)
sleep(2)
prawe.stop()
lewe.stop()
