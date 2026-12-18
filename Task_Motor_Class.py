from Motor_Driver_Class import Motor
from Encoder_Class import Encoder
from Share_Class import Share
from Observer_Class import Observer
import time
from array import array

class TaskMotor:
    def __init__(self, MDObj, EncObj, Shared, Controller, Line_Shared, Lane_Shared):
        self.MDObj = MDObj
        self.EncObj = EncObj
        self.Shared = Shared
        self.Controller = Controller
        self.Line_Shared = Line_Shared
        self.Lane_Shared = Lane_Shared
        self.Observer = Observer(self.EncObj)
        self.Km = 3.36
        self.Vdc = 9
        self.respSize = 60
        self.positions = array('f', [0.0] * self.respSize)
        self.velocitys = array('f', [0.0] * self.respSize)
        self.est_velocities = array('f', [0.0] * self.respSize)
        self.times = array('f', [0.0] * self.respSize) 
        self.voltages = array('f', [0.0] * self.respSize)

    def test(self):
        S0 = 0
        S1 = 1
        S2 = 2
        S3 = 3
        S4 = 4
        S5 = 5
        S6 = 6
        self.state = S0
        
        while True:
            if (self.state == S0): #init
                self.MDObj.set_effort(0) #set effort to 0
                self.EncObj.zero() #reset position 
                self.Observer.reset()
                Count = 0

                self.state = S1

            elif(self.state == S1): # Wait for Bool
                if self.Shared.getBool() == True: #wait for boolean
                    self.state = S2
            
            elif(self.state == S2): # Start Motor
                self.Controller.reset()
                self.EncObj.zero()
                self.Observer.reset()

                line_mode = (self.Line_Shared.getBool() or self.Lane_Shared.getBool())
                if self.Controller.getLoopType() == True:
                    effort = 0
                    vEffort = 0
                else:
                    vEffort = self.Controller.getpt() / self.Km
                    if vEffort > self.Vdc:
                        vEffort = self.Vdc
                    elif vEffort < -self.Vdc:
                        vEffort = -self.Vdc
                    effort = vEffort / self.Vdc * 100   
                self.MDObj.set_effort(effort)
                start_time = time.ticks_us() #start time

                self.state = S3
                    
            elif(self.state == S3): #get encoder data
            
                if not self.Shared.getBool():
                    self.MDObj.set_effort(0)
                    self.Controller.reset()
                    self.state = S1
                    yield self.state
                    continue
                
                self.EncObj.update() #update data
                current_time = time.ticks_us() #get time
                posData = self.EncObj.get_position()
                velData = self.EncObj.get_velocity()
                estimated_velocity = self.Observer.xhat[0]
                if line_mode == False:
                    self.positions[Count] = posData #add position data
                    self.velocitys[Count] = velData #add velocity data
                    self.est_velocities[Count] = estimated_velocity
                    elapsed_time = time.ticks_diff(current_time, start_time) / 1000 #get time period
                    self.times[Count] = elapsed_time #add time data
                    
                    Count +=1 #add count

                    if Count == self.respSize:
                        self.state = S4
                
                if self.Controller.getLoopType() == True: #Closed Loop
                    vEffort = self.Controller.getVoltage(estimated_velocity, self.EncObj.get_dt())  
                    effort = vEffort * 100 / self.Vdc
                    self.MDObj.set_effort(effort)

                else: #Open Loop
                    self.MDObj.set_effort(effort)

                actual_voltage = self.MDObj.get_effort() / 100 * self.Vdc
                if line_mode == False:
                    self.voltages[Count - 1] = actual_voltage
                self.Observer.update(actual_voltage)

            elif(self.state == S4): #end test
                self.MDObj.set_effort(0) #set effort to 0
                self.Shared.putArray((self.times, self.positions, self.velocitys, self.est_velocities, self.voltages))
                self.Shared.putBool(False) #reset boolean
                self.state = S0 
            yield self.state