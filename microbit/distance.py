from microbit import *
from time import sleep_us
from machine import time_pulse_us
from enum import *
class DISTANCE(object):
    def __init__(self, RJ_pin):
        if RJ_pin == J1:
            self.e, self.t = pin8, pin1
        elif RJ_pin == J2:
            self.e, self.t = pin12, pin2
        elif RJ_pin == J3:
            self.e, self.t = pin14, pin13
        else:
            self.e, self.t = pin16, pin15
    def get_distance(self, unit=0):
        self.e.read_digital()
        self.t.write_digital(1)
        sleep_us(10)
        self.t.write_digital(0)
        ts = time_pulse_us(self.e, 1, 25000)
        d = ts * 9 / 6 / 58
        return d if unit == 0 else d / 254