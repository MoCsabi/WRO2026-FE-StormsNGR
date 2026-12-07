#! /usr/bin/python
import threading
from time import sleep
from RPi import GPIO
BUZZ_PIN=5 #5
BUZZ_HZ=1000
BEEP_FLAG=True
def output_high():
    if BEEP_FLAG:
        GPIO.output(BUZZ_PIN,GPIO.HIGH)
def output_low():
    GPIO.output(BUZZ_PIN,GPIO.LOW)
GPIO.setup(BUZZ_PIN,GPIO.OUT)
output_low()

pwm = GPIO.PWM(BUZZ_PIN, BUZZ_HZ)
def beep_short():
    output_high()
    sleep(0.2)
    output_low()
def beep():
    output_high()
    sleep(0.5)
    output_low()
def beep_twice():
    output_high()
    sleep(0.4)
    output_low()
    sleep(0.3)
    output_high()
    sleep(0.4)
    output_low()
def beep_long():
    output_high()
    sleep(0.85)
    output_low()
def beep_parallel():
    b_t=threading.Thread(target=beep)
    b_t.start()
def beep_twice_parallel():
    b_t=threading.Thread(target=beep_twice)
    b_t.start()
def beep_short_parallel():
    b_t=threading.Thread(target=beep_short)
    b_t.start()
def beep_long_parallel():
    b_t=threading.Thread(target=beep_long)
    b_t.start()
def beepPWM(hz):
    pwm.ChangeFrequence(hz)
    pwm.start(50)
    sleep(100)
    pwm.stop()