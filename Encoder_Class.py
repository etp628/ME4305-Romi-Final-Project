from time import ticks_us, ticks_diff
from pyb import Timer

class Encoder:

    def __init__(self, tim, chA_pin, chB_pin):

        self.tim = tim
        self.tim.channel(1, pin=chA_pin, mode=Timer.ENC_AB)
        self.tim.channel(2, pin=chB_pin, mode=Timer.ENC_AB)
        
        self.position   = 0     # Total accumulated position of the encoder
        self.prev_count = 0     # Counter value from the most recent update
        self.delta      = 0     # Change in count between last two updates
        self.dt         = 0     # Amount of time between last two 
        self.prev_time  = 0

    
    def update(self):
        current_time = ticks_us() #get current time
        self.dt = ticks_diff(current_time, self.prev_time)/1000000 #find dt in seconds
        current_count = self.tim.counter() #get current count
        self.delta = current_count - self.prev_count #find delta

        if self.delta < -32768: #if delta decreases by over half the count
            self.delta += 65536 #overload
        elif self.delta > 32767: #if delta increases by over half the count
            self.delta -= 65536 #overeload

        self.position += self.delta #add delta to position
        self.prev_count = current_count #set new previous count
        self.prev_time = current_time #set new previous time
 
    def get_position(self):
        return -self.position/(120*12)*2*3.14159 #get position in rads
            
    def get_velocity(self):
        return -self.delta/self.dt/(120*12)*2*3.14159 #get velocity in rads/s
    
    def zero(self):
        self.position = 0 #zero the position
        self.prev_count = self.tim.counter() #reset counter
        self.prev_time = ticks_us() #reset time
        self.delta = 0 #reset change in count
        self.dt = 0 #reset time interval

    def get_dt(self):
        return self.dt #get dt in seconds

    def get_delta(self):
        return self.delta #get delta

    def get_time(self):
        return self.prev_time/1000000 #get time in seconds

    def get_count(self):
        return self.prev_count #get count