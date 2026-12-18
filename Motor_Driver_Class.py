from pyb import Pin, Timer

class Motor:
    
    def __init__(self, PWM, DIR, nSLP, tim, chan):
        self.nSLP_pin = Pin(nSLP, mode=Pin.OUT_PP, value=0)
        self.DIR_pin = Pin(DIR, mode=Pin.OUT_PP, value=0)
        self.PWM_chan = tim.channel(chan, pin=PWM, mode=Timer.PWM, pulse_width_percent=0)
        self.effort = 0

    def enable(self):
        self.PWM_chan.pulse_width_percent(0) #set PWM to 0
        self.nSLP_pin.high() #enable pin

    def disable(self):
        self.nSLP_pin.low() #disable pin

    def set_effort(self, effort):
        if effort > 100: #if effort is over 100
            effort = 100 #set to 100
        elif effort < -100: #if effort is under 100
            effort = -100 #set to -100
        if effort >= 0: #if effort is positive
            self.DIR_pin.low() #forward direction
            self.PWM_chan.pulse_width_percent(effort)
        else: #if effort is negative
            self.DIR_pin.high() #backward direction
            self.PWM_chan.pulse_width_percent(-effort)
        self.effort = effort
        
    def get_effort(self):
        return self.effort #returns effort

