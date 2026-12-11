from machine import Pin, PWM

MIN_RATE = 11
HALF = 32768

class stacy:
    def __init__(self,step_pin,dir_pin):
        self.pwm = PWM(Pin(step_pin), freq = 100, duty_u16=HALF)
        self.pwm.deinit()
        self.dir = Pin(dir_pin, Pin.OUT)
        self.active = False
    
    def drive(self, rate, direction):
        if rate < MIN_RATE:
            self.stop()
            return
        self.dir.value(1 if direction == 1 else 0)
        if self.active:
            self.pwm.freq(rate)
            self.pwm.duty_u16(HALF)
        else:
            self.pwm.init(freq=rate, duty_u16=HALF)
            self.active = True
    
    def stop(self):
        self.pwm.deinit()
        self.active = False
