from microbit import i2c
from microbit import *
from time import *
A_=0x10
class motor():
    A = 1
    B = 2
    C = 3
    D = 4
class direction():
    clockwise = 1
    counterclockwise = 2
class MotorFunction():
    turns = 1
    degrees = 2
    seconds = 3
class NEZHA_V2(object):
    def __init__(self):
        i2c.init()
    def Motorspeed(self, motor, direction, speed, MotorFunction):
        i2c.write(A_, bytearray([0xFF, 0xF9, motor, direction, 0x70, (speed >> 8) & 0xFF, MotorFunction, speed & 0xFF]))
    def nezha2MotorStop(self, motor):
        i2c.write(A_, bytearray([0xFF, 0xF9, motor, 0x00, 0x5F, 0x00, 0xF5, 0x00]))
    def nezha2MotorSpeedCtrolExport(self, motor, speed):
        i2c.write(A_, bytearray([0xFF, 0xF9, motor, 1 if speed > 0 else 2, 0x60, abs(speed), 0xF5, 0x00]))
    def readServoAbsolutePostion(self, motor):
        i2c.write(A_, bytearray([0xFF, 0xF9, motor, 0x00, 0x46, 0x00, 0xF5, 0x00]))
        sleep_ms(4)
        r = i2c.read(A_, 4)
        p = (r[3] << 24) | (r[2] << 16) | (r[1] << 8) | r[0]
        while p < 0:
            p += 3600
        return (p % 3600) * 0.1