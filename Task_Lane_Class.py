import array
from time import ticks_ms, ticks_diff
import math

class TaskLane:
    def __init__(self, Line_Sensor, Line_Shared, R_Controller, L_Controller, imu, L_Enc, R_Enc):
        self.Line_Sensor = Line_Sensor
        self.L_Controller = L_Controller
        self.R_Controller = R_Controller
        self.imu = imu
        self.L_Enc = L_Enc
        self.R_Enc = R_Enc
        self.Line_Shared = Line_Shared
        self.Kp_yaw = 0.5
        self.Kp_line = 0.1
        self.base_yaw = 2
        self.mode = 0
        self.yawSP = 0
        self.yawErr= 0
        self.lineTime = 15
        self.r = 35
        self.reckon = 0
        self.midpt = 84
        self.direction = -1

    def change(self):
        S0 = 0
        S1 = 1
        S2 = 2
        S3 = 3
        S4 = 4
        S5 = 5
        S6 = 6
        S7 = 7

        self.state = S0

        while True:
            if self.state == S0:
                self.Count = 0
                self.centroid = None
                self.state = S1

            elif self.state == S1:
                if self.Line_Shared.getBool() == True:
                    self.Line_Sensor.qtr_evens.high()
                    self.Line_Sensor.qtr_odds.high()
                    self.Count = 0
                    self.base_velocity = self.Line_Shared.getVelocity()
                    self.L_Controller.setpt(self.base_velocity)
                    self.R_Controller.setpt(self.base_velocity)   
                    self.startTime = ticks_ms()     
                    self.state = S2

            elif self.state == S2:
                if self.Line_Shared.getBool() == False:
                    self.L_Controller.setpt(0)
                    self.R_Controller.setpt(0)
                    self.Line_Sensor.qtr_evens.low()
                    self.Line_Sensor.qtr_odds.low()
                    self.state = S1
                    yield self.state
                    continue

                self.readings = self.Line_Sensor.read_sensors()
                self.weights = self.Line_Sensor.normalize_sensors(self.readings)
                self.centroid = self.Line_Sensor.calculate_centroid(self.weights)


                if all(w < 0.1 for w in self.weights):
                    print("All White")
                    self.state = S4

                elif all(w > 0.9 for w in self.weights):
                    print("All Black")
                    self.state = S4

                elif self.centroid is None:
                    self.state = S4  # Invalid centroid
                else:
                    self.state = S3  # Calculate steering correction

            elif self.state == S3:
                if self.Line_Shared.getBool() == False:
                    self.L_Controller.setpt(0)
                    self.R_Controller.setpt(0)
                    self.Line_Sensor.qtr_evens.low()
                    self.Line_Sensor.qtr_odds.low()
                    self.state = S1
                    yield self.state
                    continue
                correction = self.Kp_line * self.centroid

                left_velocity = self.base_velocity - correction
                right_velocity = self.base_velocity + correction

                left_velocity = max(0, min(20, left_velocity))
                right_velocity = max(0, min(20, right_velocity))

                self.L_Controller.setpt(left_velocity)
                self.R_Controller.setpt(right_velocity)
                self.Count +=1
                
                if self.Count == self.lineTime:
                    self.Line_Sensor.qtr_evens.low()
                    self.Line_Sensor.qtr_odds.low()
                    self.heading_start = self.imu.euler()[0] * 3.14159 / 180
                    self.prev_time = ticks_ms()
                    self.reckon = 0
                    self.state = S5
                
                else:
                    self.state = S2


            elif self.state == S4:
                self.Line_Sensor.qtr_evens.low()
                self.Line_Sensor.qtr_odds.low()
                self.reckon = 0
                self.L_Controller.setpt(self.base_velocity)
                self.R_Controller.setpt(self.base_velocity)
                self.Line_Shared.putBool(False)
                self.state = S1

            elif self.state == S5:  # Read IMU
                if self.Line_Shared.getBool() == False:
                    self.L_Controller.setpt(self.base_velocity)
                    self.R_Controller.setpt(self.base_velocity)
                    self.state = S1
                    yield self.state
                    continue

                self.heading, self.yawRate = self.imu.read_imu(self.heading_start)
                reckonCurrTime = ticks_ms()
                self.dt = ticks_diff(reckonCurrTime,self.prev_time)/1000
                vk = self.r/2*(self.L_Enc.get_velocity() + self.R_Enc.get_velocity())
                self.reckon += self.direction*vk*math.sin(self.heading)*self.dt
                self.prev_time = reckonCurrTime
                
                if self.reckon < self.midpt:
                    self.yawSP = self.direction*self.base_yaw
                    self.yawErr = self.yawSP - self.yawRate
                    self.state = S6

                elif self.reckon < 2*self.midpt:
                    self.yawSP = -self.direction*self.base_yaw
                    self.yawErr = self.yawSP - self.yawRate
                    self.state = S7

                else:
                    self.state = S4


            elif self.state == S6:
                if self.Line_Shared.getBool() == False:
                    self.L_Controller.setpt(self.base_velocity)
                    self.R_Controller.setpt(self.base_velocity)
                    self.state = S1
                    yield self.state
                    continue

                yawCorrection = self.Kp_yaw * self.yawErr

                leftYawVelo = self.base_velocity - yawCorrection
                rightYawVelo = self.base_velocity + yawCorrection

                leftYawVelo = max(0, min(20, leftYawVelo))
                rightYawVelo = max(0, min(20, rightYawVelo))
                self.L_Controller.setpt(leftYawVelo)
                self.R_Controller.setpt(rightYawVelo)
                self.Count +=1
                self.state = S5

            elif self.state == S7:
                if self.Line_Shared.getBool() == False:
                    self.L_Controller.setpt(self.base_velocity)
                    self.R_Controller.setpt(self.base_velocity)
                    self.state = S1
                    yield self.state
                    continue

                yawCorrection = self.Kp_yaw * self.yawErr

                leftYawVelo = self.base_velocity - yawCorrection
                rightYawVelo = self.base_velocity + yawCorrection

                leftYawVelo = max(0, min(20, leftYawVelo))
                rightYawVelo = max(0, min(20, rightYawVelo))

                self.L_Controller.setpt(leftYawVelo)
                self.R_Controller.setpt(rightYawVelo)
                self.Count +=1
                self.state = S5

            yield self.state