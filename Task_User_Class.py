from Task_Motor_Class import TaskMotor 
from Motor_Driver_Class import Motor
from Share_Class import Share
import pyb
import gc

class TaskUser:

    def __init__(self,  R_Shared, L_Shared, R_Controller, L_Controller, Line_Shared, Lane_Task, Track_Shared, Line_Task):
        self.R_Shared = R_Shared
        self.L_Shared = L_Shared
        self.R_Controller = R_Controller
        self.L_Controller = L_Controller
        self.Line_Shared = Line_Shared
        self.Line_Task = Line_Task
        self.Track_Shared = Track_Shared
        self.Lane_Task = Lane_Task

    def run(self):
        S0 = 0
        S1 = 1
        S2 = 2
        S3 = 3
        S4 = 4
        S5 = 5
        S6 = 6
        S7 = 7
        S8 = 8
        S9 = 9
        S10 = 10
        S11 = 11
        S12 = 12
        S13 = 13
        S14 = 14
        self.state = S0
        self.setvelocity = 0
        ON = 1
        
        while ON == 1:
            if (self.state == S0): #init
                ser = pyb.USB_VCP()
                button = pyb.Switch()
                digits: set = set(map(str, range(10)))
                term: set = {"\r", "\n"}
                value: float = 0
                char_buf: list = []

                self.L_Controller.setpgain(1.5)
                self.R_Controller.setpgain(1.5)
                self.L_Controller.setigain(3)
                self.R_Controller.setigain(3)
                self.Line_Shared.putKpLine(0.4)
                self.Lane_Task.Kp_line = 0.2
                self.Lane_Task.Kp_yaw = 0.5
                self.setvelocity = 5
                self.Line_Shared.putVelocity(self.setvelocity)
                self.Lane_Task.base_velocity = self.setvelocity
                self.L_Controller.setpt(self.setvelocity)
                self.R_Controller.setpt(self.setvelocity)

                self.state = S1

            elif (self.state == S1): #print home
                gc.collect()
                
                Vreq = self.setvelocity
                Kp = self.L_Controller.getpgain()
                Ki = self.L_Controller.getigain()
                Kp_line = self.Line_Shared.getKpLine()
                Kp_yaw = self.Lane_Task.Kp_yaw

                if self.L_Controller.getLoopType() == True:
                    loop = "Closed"
                else:
                    loop = "Open"
                
                print(f"""
+------------------------------------------------------------------------------+
| ME 4305 Romi Motor Test Interface                                            |
+-----+------------------------------------------------------------------------+
| h/H | Print help menu                                                        |
| o/O | Set as Open Loop Test                                                  |
| c/C | Set as Closed Loop Test                                                |
| v/V | Set Velocity                                                           |
| p/P | Set Proportional Gain                                                  |
| i/I | Set Integral Gain                                                      |
| k/K | Set Line Follow Gain                                                   |
| y/Y | Set Yaw Gain                                                           |
| l/L | Collect and print a response from the left motor                       |
| r/R | Collect and print a response from the right motor                      |
| f/F | Run Follow Line Patten                                                 |
| e/E | Exit the Program Safely                                                |
+-----+------------------------------------------------------------------------+
Vreq: {Vreq:.2f} rad/s | Kp: {Kp:.2f} | Ki: {Ki:.2f} | Kp Line: {Kp_line:.2f}| Kp Yaw: {Kp_yaw:.2f}| Mode: {loop:<6}
""")
                self.state = S2

            elif (self.state == S2): #wait for input
                    if button():
                        print("Running Track")
                        self.Track_Shared.putBool(True)
                        button_released = False
                        self.state = S14


                    elif ser.any():
                        char_in = ser.read(1).decode()
                        if char_in in {"H", "h"}: #help screen
                            print(char_in)
                            self.state = S3
                        elif char_in in {"O", "o"}: #set open loop
                            print(char_in)
                            print("Set as Open Loop")
                            self.state = S4                        
                        elif char_in in {"C", "c"}: #set closed loop
                            print(char_in)
                            print("Set as Closed Loop")
                            self.state = S5
                        elif char_in in {"V", "v"}: #set velocity
                            print(char_in)
                            print("Set Velocity")    
                            self.state = S6                                                
                        elif char_in in {"P", "p"}: #set proportional gain
                            print(char_in)
                            print("Set Porportional Gain")
                            self.state = S7
                        elif char_in in {"I", "i"}: #set integral gain
                            print(char_in)
                            print("Set Integral Gain")
                            self.state = S8    
                        elif char_in in {"K", "k"}: #set line gain
                            print(char_in)
                            print("Set Line Follow Gain")
                            self.state = S9 
                        elif char_in in {"Y", "y"}: #set yaw gain
                            print(char_in)
                            print("Set Yaw Gain")
                            self.state = S10
                        elif char_in in {"L", "l"}: #left motor test
                            print(char_in)
                            self.state = S11
                        elif char_in in {"R", "r"}: #right motor test
                            print(char_in)
                            self.state = S12
                        elif char_in in {"F", "f"}: #run follow line pattern
                            print(char_in)
                            self.state = S13
                        elif char_in in {"E", "e"}:
                            print(char_in)
                        
                            self.Line_Shared.putBool(False)
                            self.L_Shared.putBool(False)
                            self.R_Shared.putBool(False)
                        
                            print("Program terminated safely")
                            ON = 0

            elif (self.state == S3): #print help
                print("""
The suggested loop type, gains, and set velocity are already inputted for you.
You can change accordingingly and test each wheel individually.
Run follow line by inputting "f".
                """)
                self.state = S1                    

            elif (self.state == S4): #set as open loop
                self.L_Controller.loopType(False)
                self.R_Controller.loopType(False)
                self.state = S1

            elif (self.state == S5): #set as closed loop
                self.L_Controller.loopType(True)
                self.R_Controller.loopType(True)
                self.state = S1                

            elif (self.state == S6): #set velocity
                if ser.any():
                    char_in = ser.read(1).decode()
                    
                    if char_in in digits:
                        ser.write(char_in)
                        char_buf.append(char_in)

                    elif char_in == "-" and len(char_buf) == 0:
                        ser.write(char_in)
                        char_buf.append(char_in)

                    elif char_in == "\x7f" and len(char_buf) > 0:
                        ser.write(char_in)
                        char_buf.pop()

                    elif char_in == "." and "." not in char_buf:
                        ser.write(char_in)
                        char_buf.append(char_in)

                    elif char_in in term:
                        if len(char_buf) == 0:
                            ser.write("\r\n")
                            ser.write("Invalid Input. Try Again.\r\n")
                            char_buf = []

                        elif char_buf not in [["-"], ["."], ["-", "."]]:
                            ser.write("\r\n")
                            value = float("".join(char_buf))
                            if value > 100:
                                ser.write("Invalid Input. Try Again.\r\n")
                                char_buf = []

                            elif value < -100:
                                ser.write("Invalid Input. Try Again.\r\n")
                                char_buf = []
                            else:
                                ser.write(f"Velocity set to {value} rad/s\r\n")
                                self.setvelocity = value
                                self.Line_Shared.putVelocity(value)
                                self.Lane_Task.base_velocity = value
                                self.L_Controller.setpt(value)
                                self.R_Controller.setpt(value)
                                char_buf = []
                                self.state = S1                    

            elif (self.state == S7): #set proportional gain
                if ser.any():
                    char_in = ser.read(1).decode()
                    
                    if char_in in digits:
                        ser.write(char_in)
                        char_buf.append(char_in)

                    elif char_in == "\x7f" and len(char_buf) > 0:
                        ser.write(char_in)
                        char_buf.pop()

                    elif char_in == "." and "." not in char_buf:
                        ser.write(char_in)
                        char_buf.append(char_in)

                    elif char_in in term:
                        if len(char_buf) == 0:
                            ser.write("\r\n")
                            ser.write("Invalid Input. Try Again.\r\n")
                            char_buf = []

                        elif char_buf not in [["-"], ["."], ["-", "."]]:
                            ser.write("\r\n")
                            value = float("".join(char_buf))
                            
                            if value > 100:
                                ser.write("Invalid Input. Try Again.\r\n")
                                char_buf = []

                            elif value < -100:
                                ser.write("Invalid Input. Try Again.\r\n")
                                char_buf = []

                            else:
                                ser.write(f"Kp set to {value}\r\n")
                                self.L_Controller.setpgain(value)
                                self.R_Controller.setpgain(value)
                                char_buf = []
                                self.state = S1                

            elif (self.state == S8): #set integral gain
                if ser.any():
                    char_in = ser.read(1).decode()
                    
                    if char_in in digits:
                        ser.write(char_in)
                        char_buf.append(char_in)

                    elif char_in == "\x7f" and len(char_buf) > 0:
                        ser.write(char_in)
                        char_buf.pop()

                    elif char_in == "." and "." not in char_buf:
                        ser.write(char_in)
                        char_buf.append(char_in)

                    elif char_in in term:
                        if len(char_buf) == 0:
                            ser.write("\r\n")
                            ser.write("Invalid Input. Try Again.\r\n")
                            char_buf = []

                        elif char_buf not in [["-"], ["."], ["-", "."]]:
                            ser.write("\r\n")
                            value = float("".join(char_buf))
                            
                            if value > 100:
                                ser.write("Invalid Input. Try Again.\r\n")
                                char_buf = []

                            elif value < -100:
                                ser.write("Invalid Input. Try Again.\r\n")
                                char_buf = []

                            else:
                                ser.write(f"Ki set to {value}\r\n")
                                self.L_Controller.setigain(value)
                                self.R_Controller.setigain(value)
                                char_buf = []
                                self.state = S1  

            elif (self.state == S9): #set line gain
                if ser.any():
                    char_in = ser.read(1).decode()
                    
                    if char_in in digits:
                        ser.write(char_in)
                        char_buf.append(char_in)

                    elif char_in == "\x7f" and len(char_buf) > 0:
                        ser.write(char_in)
                        char_buf.pop()

                    elif char_in == "." and "." not in char_buf:
                        ser.write(char_in)
                        char_buf.append(char_in)

                    elif char_in in term:
                        if len(char_buf) == 0:
                            ser.write("\r\n")
                            ser.write("Invalid Input. Try Again.\r\n")
                            char_buf = []

                        elif char_buf not in [["-"], ["."], ["-", "."]]:
                            ser.write("\r\n")
                            value = float("".join(char_buf))
                            
                            if value > 100:
                                ser.write("Invalid Input. Try Again.\r\n")
                                char_buf = []

                            elif value < -100:
                                ser.write("Invalid Input. Try Again.\r\n")
                                char_buf = []

                            else:
                                ser.write(f"Kp Line set to {value}\r\n")
                                self.Lane_Task.Kp_line = value
                                self.Line_Shared.putKpLine(value)
                                char_buf = []
                                self.state = S1  

            elif (self.state == S10): #set yaw gain
                if ser.any():
                    char_in = ser.read(1).decode()
                    
                    if char_in in digits:
                        ser.write(char_in)
                        char_buf.append(char_in)

                    elif char_in == "\x7f" and len(char_buf) > 0:
                        ser.write(char_in)
                        char_buf.pop()

                    elif char_in == "." and "." not in char_buf:
                        ser.write(char_in)
                        char_buf.append(char_in)

                    elif char_in in term:
                        if len(char_buf) == 0:
                            ser.write("\r\n")
                            ser.write("Invalid Input. Try Again.\r\n")
                            char_buf = []

                        elif char_buf not in [["-"], ["."], ["-", "."]]:
                            ser.write("\r\n")
                            value = float("".join(char_buf))
                            
                            if value > 100:
                                ser.write("Invalid Input. Try Again.\r\n")
                                char_buf = []

                            elif value < -100:
                                ser.write("Invalid Input. Try Again.\r\n")
                                char_buf = []

                            else:
                                ser.write(f"Kp Yaw set to {value}\r\n")
                                self.Lane_Task.Kp_yaw = value
                                char_buf = []
                                self.state = S1  

            elif (self.state == S11): #left motor test
                self.L_Shared.putBool(True) #raise flag
                self.R_Shared.putBool(True) #raise flag               
                print("Left Motor Test")
                while self.L_Shared.getBool() == True:
                    yield self.state
                print(f"Set Point: {self.setvelocity} rad/s")
                print("Time (ms), Position (rad), Velocity (rad/s), Estimated Velocity (rad/s), Voltage (V), Set Point (rad/s)")
                times, positions, velocities, est_velocities, voltages = self.L_Shared.getArray()
                for i in range(len(times)):
                    print("{:.3f}, {:.3f}, {:.3f}, {:.3f}, {:.3f}, {:.3f}".format(
                        times[i], positions[i], velocities[i],
                        est_velocities[i], voltages[i], self.setvelocity))
                    yield self.state
                print("Done")
                times = None
                positions = None
                velocities = None
                voltages = None
                self.state = S1
                
            elif (self.state == S12): #right motor test
                self.R_Shared.putBool(True) #raise flag
                self.L_Shared.putBool(True) #raise flag
                print("Right Motor Test")
                while self.R_Shared.getBool() == True:
                    yield self.state                
                print("Time (ms), Position (rad), Velocity (rad/s), Estimated Velocity (rad/s), Voltage (V), Set Point (rad/s)")
                times, positions, velocities, est_velocities, voltages = self.R_Shared.getArray()
                for i in range(len(times)):
                    print("{:.3f}, {:.3f}, {:.3f}, {:.3f}, {:.3f}, {:.3f}".format(
                        times[i], positions[i], velocities[i],
                        est_velocities[i], voltages[i], self.setvelocity))
                    yield self.state
                print("Done")
                times = None
                positions = None
                velocities = None
                voltages = None                    
                self.state = S1

            elif (self.state == S13): #run follow line pattern
                self.L_Controller.loopType(True)
                self.R_Controller.loopType(True)
                self.Line_Shared.putVelocity(self.setvelocity)
                self.Line_Shared.putBool(True)
                self.L_Shared.putBool(True) #raise flag
                self.R_Shared.putBool(True) #raise flag                
                while self.Line_Shared.getBool() == True:
                    if ser.any():
                        char_in = ser.read(1).decode()
                            
                        if char_in in {"E", "e"}:
                            self.Line_Shared.putBool(False)
                            self.L_Shared.putBool(False)
                            self.R_Shared.putBool(False)
                            break

                    yield self.state 

                self.L_Shared.putBool(False) #raise flag
                self.R_Shared.putBool(False) #raise flag                 
                print("Line Following Done")              
                #print("Time (s), Centroid (mm)") #print titles
                #self.LineData = self.Line_Shared.getLineArray()
                #for elapsed_time, centroid in self.LineData: #print data
                    #print("{:.3f}, {:.3f}".format(elapsed_time, centroid))
                    #yield self.state
                #print("Done")
                self.state = S1
            
            elif self.state == S14:

                if not button():
                    button_released = True

                if button() and button_released:
                    self.Track_Shared.putBool(False)
                    self.Line_Shared.putBool(False)
                    self.L_Shared.putBool(False)
                    self.R_Shared.putBool(False)

                    print("Track Reset")

                    while button():
                        yield self.state

                    self.state = S1

                elif not self.Track_Shared.getBool():
                    self.state = S1

            yield self.state