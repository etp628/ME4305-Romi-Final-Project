from Encoder_Class import Encoder

class ClosedLoop:
    def __init__(self):
        self.gainp_val = 0
        self.gaini_val = 0
        self.velo_error = 0
        self.error = 0
        self.point = 0  
        self.esum = 0
        self.type = False
        self.vEffort = 0
        self.Km = 3.36
        self.Kaw = 10.0
        self.Vdc = 9

    def getwrongVoltage(self, velocity, dt):
        self.velocity = velocity
        self.error = self.point - self.velocity
        pOut = self.gainp_val * self.error

        self.newEsum = self.esum + self.error * dt

        iOut = self.gaini_val * self.newEsum
        totalOut = pOut + iOut
        self.vEffort = totalOut / self.Km

        if (self.vEffort > 9 and self.error > 0) or (self.vEffort < -9 and self.error < 0):
            iOut = self.gaini_val * self.esum
            totalOut = pOut + iOut
        else:
            self.esum = self.newEsum

        self.vEffort = totalOut / self.Km

        if self.vEffort > 9:
            self.vEffort = 9
        elif self.vEffort < -9:
            self.vEffort = -9

        return self.vEffort
    
    def getVoltage(self, velocity, dt):
        self.velocity = velocity
        self.error = self.point - self.velocity

        # Calculate proportional and integral outputs
        pOut = self.gainp_val * self.error
        iOut = self.gaini_val * self.esum

        # Calculate requested voltage
        totalOut = pOut + iOut
        requested_voltage = totalOut / self.Km

        # Apply voltage saturation
        self.vEffort = max(-self.Vdc, min(self.Vdc, requested_voltage))

        # Calculate saturation residual
        residual = self.vEffort - requested_voltage

        # Update integral only if not winding up further
        if residual == 0 or residual * self.error >= 0:
            self.esum += self.error * dt

        return self.vEffort

    def setpgain(self, gainp_val: float):
        self.gainp_val = gainp_val
    
    def setigain(self, gaini_val: float):        
        self.gaini_val = gaini_val         

    def setpt(self, point: float):
        self.point = point

    def getpt(self):
        point = self.point 
        return point

    def getpgain(self):
        gainp_val = self.gainp_val
        return gainp_val

    def getigain(self):
        gaini_val = self.gaini_val
        return gaini_val
    
    def loopType(self, type: bool): #False is OL, True is CL
        self.type = type
        
    def getLoopType(self):
        type = self.type
        return type

    def reset(self):
        self.esum = 0
        self.error = 0
        self.vEffort = 0
