from array import array

class Share:
    def __init__(self, Initial_Value=False):
        self.value = Initial_Value                     #Initial True or False Boolean
        self.CollectedData = None   #Array for Collecting Wheel Data
        self.InputVoltage = 0
        self.LineArrayData = None
        self.trackBool = False
        self.base_velocity = 5
        self.Kp_line = 0.4

    def putBool(self, value):               #Altering the Run Flag for the Wheel Start Test
        self.value = value
 
    def getBool(self):                      #Providing the Run Flag for the Wheel Start Test
        return self.value        
   
    def putArray(self, InputData):          #Entering data into Wheel Test Array
        self.CollectedData = InputData
        
    def getArray(self):                     #Providing Wheel Test Array data and setting array back to 0
        data = self.CollectedData
        self.CollectedData = None
        return data  

    def putLineArray(self, LineArrayData):  #Entering Centroid Data collection Array
        self.LineArrayData = LineArrayData

    def getLineArray(self):                 #Providing array data from the line test and setting that array back to 0
        lineData = self.LineArrayData
        self.LineArrayData = None
        return lineData

    def putVelocity(self, velocity):
        self.base_velocity = velocity

    def getVelocity(self):
        return self.base_velocity

    def putKpLine(self, Kp_line):
        self.Kp_line = Kp_line

    def getKpLine(self):
        return self.Kp_line      

        

