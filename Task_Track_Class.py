class Track:
    def __init__(self, Track_Share, Line_Shared, Lane_Shared,
             L_Shared, R_Shared, L_Controller, R_Controller,
             imu, L_Enc, R_Enc, bump_sensor):
        self.Track_Share = Track_Share
        self.Line_Shared = Line_Shared
        self.Lane_Shared = Lane_Shared
        self.L_Shared = L_Shared
        self.R_Shared = R_Shared
        self.L_Controller = L_Controller
        self.R_Controller = R_Controller
        self.imu = imu
        self.L_Enc = L_Enc
        self.R_Enc = R_Enc
        self.bump_sensor = bump_sensor
        self.r = 0.035

    def Go(self):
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
        self.state = S0

        while True:
            if self.state != S1 and not self.Track_Share.getBool():
                self.state = S0

            if self.state == S0: #init
                self.Track_Share.putBool(False)
                self.Line_Shared.putBool(False)
                self.Lane_Shared.putBool(False)
                self.L_Shared.putBool(False)
                self.R_Shared.putBool(False)
                self.L_Controller.setpt(0)
                self.R_Controller.setpt(0)
                self.L_Controller.reset()
                self.R_Controller.reset()
                self.state = S1

            elif self.state == S1: #wait for bool
                if self.Track_Share.getBool() == True:
                    self.L_Controller.loopType(True)
                    self.R_Controller.loopType(True)
                    self.state = S2

            elif self.state == S2: #lane change
                self.Lane_Shared.putVelocity(12)
                self.Lane_Shared.putBool(True)
                self.L_Shared.putBool(True)
                self.R_Shared.putBool(True)

                while self.Lane_Shared.getBool() == True:
                    yield self.state

                    if not self.Track_Share.getBool():
                        break

                if not self.Track_Share.getBool():
                    self.state = S0
                    continue

                self.Line_Shared.putBool(True)
                self.state = S3

            elif self.state == S3: #line follow

                self.Line_Shared.putVelocity(8)
                self.Line_Shared.putKpLine(0.3)

                self.Line_Shared.putBool(True)
                self.L_Shared.putBool(True)
                self.R_Shared.putBool(True)

                while self.Line_Shared.getBool() == True:
                    yield self.state

                    if not self.Track_Share.getBool():
                        break

                if not self.Track_Share.getBool():
                    self.state = S0
                    continue

                self.state = S4

            elif self.state == S4:

                self.Line_Shared.putBool(False)
                self.Lane_Shared.putBool(False)

                # Turn 12 degrees clockwise
                heading_start = self.imu.euler()[0]*3.14159/180
                self.L_Controller.setpt(3)
                self.R_Controller.setpt(-3)

                heading, yawRate = self.imu.read_imu(heading_start)

                while heading > -12*3.14159/180:
                    yield self.state

                    if not self.Track_Share.getBool():
                        break
                    heading, yawRate = self.imu.read_imu(heading_start)

                if not self.Track_Share.getBool():
                    self.state = S0
                    continue

                # Move forward 0.15 m
                L_start = self.L_Enc.get_position()
                R_start = self.R_Enc.get_position()
                distance = 0

                self.L_Controller.reset()
                self.R_Controller.reset()

                self.L_Controller.setpt(7)
                self.R_Controller.setpt(7)

                while distance < 0.125:
                    yield self.state

                    if not self.Track_Share.getBool():
                        break
                    distance = self.r/2*(
                        self.L_Enc.get_position() - L_start +
                        self.R_Enc.get_position() - R_start)

                if not self.Track_Share.getBool():
                    self.state = S0
                    continue

                # Turn 90 degrees clockwise
                heading_start = self.imu.euler()[0]*3.14159/180
                heading, yawRate = self.imu.read_imu(heading_start)

                while heading > -89*3.14159/180:

                    if heading > -70*3.14159/180:
                        self.L_Controller.setpt(7)
                        self.R_Controller.setpt(-7)
                    else:
                        self.L_Controller.setpt(1)
                        self.R_Controller.setpt(-1)

                    yield self.state

                    if not self.Track_Share.getBool():
                        break
                    heading, yawRate = self.imu.read_imu(heading_start)

                if not self.Track_Share.getBool():
                    self.state = S0
                    continue

                # Reset PI controllers after turning
                self.L_Controller.reset()
                self.R_Controller.reset()

                # Move forward until bump sensor is activated
                self.L_Controller.setpt(7)
                self.R_Controller.setpt(7)

                while not self.bump_sensor.check():
                    yield self.state

                    if not self.Track_Share.getBool():
                        break

                if not self.Track_Share.getBool():
                    self.state = S0
                    continue

                # Stop
                self.L_Controller.setpt(0)
                self.R_Controller.setpt(0)
                self.state = S5

            elif self.state == S5:

                # Reset PI controllers
                self.L_Controller.reset()
                self.R_Controller.reset()

                # Move backward 0.05 m
                L_start = self.L_Enc.get_position()
                R_start = self.R_Enc.get_position()
                distance = 0

                self.L_Controller.setpt(-7)
                self.R_Controller.setpt(-7)

                while distance > -0.025:
                    yield self.state

                    if not self.Track_Share.getBool():
                        break
                    distance = self.r/2*(
                        self.L_Enc.get_position() - L_start +
                        self.R_Enc.get_position() - R_start)

                if not self.Track_Share.getBool():
                    self.state = S0
                    continue

                # Reset PI controllers
                self.L_Controller.reset()
                self.R_Controller.reset()

                # Turn 90 degrees counterclockwise
                heading_start = self.imu.euler()[0]*3.14159/180
                heading, yawRate = self.imu.read_imu(heading_start)

                while heading < 87*3.14159/180:

                    if heading < 70*3.14159/180:
                        self.L_Controller.setpt(-7)
                        self.R_Controller.setpt(7)
                    else:
                        self.L_Controller.setpt(-1)
                        self.R_Controller.setpt(1)

                    yield self.state

                    if not self.Track_Share.getBool():
                        break
                    heading, yawRate = self.imu.read_imu(heading_start)

                if not self.Track_Share.getBool():
                    self.state = S0
                    continue

                # Reset PI controllers after turning
                self.L_Controller.reset()
                self.R_Controller.reset()

                # Line follow until all black
                self.Line_Shared.putVelocity(5)
                self.Line_Shared.putKpLine(0.3)
                self.Line_Shared.putBool(True)
                self.L_Shared.putBool(True)
                self.R_Shared.putBool(True)

                while self.Line_Shared.getBool() == True:
                    yield self.state

                    if not self.Track_Share.getBool():
                        break

                if not self.Track_Share.getBool():
                    self.state = S0
                    continue

                self.L_Controller.setpt(0)
                self.R_Controller.setpt(0)
                self.state = S6


            elif self.state == S6:
                # Reset PI controllers
                self.L_Controller.reset()
                self.R_Controller.reset()

                # Move forward 0.075 m
                L_start = self.L_Enc.get_position()
                R_start = self.R_Enc.get_position()
                distance = 0

                self.L_Controller.setpt(6)
                self.R_Controller.setpt(6)

                while distance < 0.075:
                    yield self.state

                    if not self.Track_Share.getBool():
                        break
                    distance = self.r/2*(
                        self.L_Enc.get_position() - L_start +
                        self.R_Enc.get_position() - R_start)

                if not self.Track_Share.getBool():
                    self.state = S0
                    continue

                # Reset PI controllers
                self.L_Controller.reset()
                self.R_Controller.reset()

                # Turn 90 degrees counterclockwise
                heading_start = self.imu.euler()[0]*3.14159/180
                heading, yawRate = self.imu.read_imu(heading_start)

                while heading < 85*3.14159/180:

                    if heading < 70*3.14159/180:
                        self.L_Controller.setpt(-7)
                        self.R_Controller.setpt(7)
                    else:
                        self.L_Controller.setpt(-1)
                        self.R_Controller.setpt(1)

                    yield self.state

                    if not self.Track_Share.getBool():
                        break
                    heading, yawRate = self.imu.read_imu(heading_start)

                if not self.Track_Share.getBool():
                    self.state = S0
                    continue

                # Reset PI controllers
                self.L_Controller.reset()
                self.R_Controller.reset()

                # Move forward 0.35 m
                L_start = self.L_Enc.get_position()
                R_start = self.R_Enc.get_position()
                distance = 0

                self.L_Controller.setpt(7)
                self.R_Controller.setpt(7)

                while distance < 0.325:
                    yield self.state

                    if not self.Track_Share.getBool():
                        break
                    distance = self.r/2*(
                        self.L_Enc.get_position() - L_start +
                        self.R_Enc.get_position() - R_start)

                if not self.Track_Share.getBool():
                    self.state = S0
                    continue

                # Reset PI controllers
                self.L_Controller.reset()
                self.R_Controller.reset()

                # Turn 155 degrees clockwise
                heading_start = self.imu.euler()[0]*3.14159/180
                heading, yawRate = self.imu.read_imu(heading_start)

                while heading > -165*3.14159/180:

                    if heading > -144*3.14159/180:
                        self.L_Controller.setpt(7)
                        self.R_Controller.setpt(-7)
                    else:
                        self.L_Controller.setpt(1)
                        self.R_Controller.setpt(-1)

                    yield self.state

                    if not self.Track_Share.getBool():
                        break
                    heading, yawRate = self.imu.read_imu(heading_start)

                if not self.Track_Share.getBool():
                    self.state = S0
                    continue

                # Reset PI controllers
                self.L_Controller.reset()
                self.R_Controller.reset()

                # Move forward 0.37 m
                L_start = self.L_Enc.get_position()
                R_start = self.R_Enc.get_position()
                distance = 0

                self.L_Controller.setpt(7)
                self.R_Controller.setpt(7)

                while distance < 0.37:
                    yield self.state

                    if not self.Track_Share.getBool():
                        break
                    distance = self.r/2*(
                        self.L_Enc.get_position() - L_start +
                        self.R_Enc.get_position() - R_start)

                if not self.Track_Share.getBool():
                    self.state = S0
                    continue

                # Reset PI controllers
                self.L_Controller.reset()
                self.R_Controller.reset()

                self.state = S7

            elif self.state == S7:

                # Start line following
                self.Line_Shared.putVelocity(8)
                self.Line_Shared.putBool(True)
                self.L_Shared.putBool(True)
                self.R_Shared.putBool(True)

                L_start = self.L_Enc.get_position()
                R_start = self.R_Enc.get_position()
                distance = 0
                heading_saved = None

                while self.Line_Shared.getBool() == True:

                    distance = self.r/2*(
                        self.L_Enc.get_position() - L_start +
                        self.R_Enc.get_position() - R_start)

                    # Record heading after 20 cm
                    if distance >= 0.20 and heading_saved is None:
                        heading_saved = self.imu.euler()[0]*3.14159/180
                        print("Heading Recorded")

                    # Start checking heading after 50 cm
                    if distance >= 0.50 and heading_saved is not None:

                        heading, yawRate = self.imu.read_imu(heading_saved)

                        if abs(heading) < 3*3.14159/180:
                            print("Heading Matched")
                            break

                    yield self.state

                    if not self.Track_Share.getBool():
                        break

                if not self.Track_Share.getBool():
                    self.state = S0
                    continue

                # Only continue if the heading was matched
                if self.Line_Shared.getBool() == True:

                    # Disable line following
                    self.Line_Shared.putBool(False)

                    self.L_Controller.reset()
                    self.R_Controller.reset()

                    # Move straight forward 0.15 m
                    L_start = self.L_Enc.get_position()
                    R_start = self.R_Enc.get_position()
                    distance = 0

                    self.L_Controller.setpt(10)
                    self.R_Controller.setpt(10)

                    while distance < 0.15:
                        yield self.state

                        if not self.Track_Share.getBool():
                            break
                        distance = self.r/2*(
                            self.L_Enc.get_position() - L_start +
                            self.R_Enc.get_position() - R_start)

                    if not self.Track_Share.getBool():
                        self.state = S0
                        continue

                    # Reset PI controllers
                    self.L_Controller.reset()
                    self.R_Controller.reset()

                    # Resume line following
                    self.Line_Shared.putVelocity(7)
                    self.Line_Shared.putKpLine(0.4)
                    self.Line_Shared.putBool(True)
                    self.Line_Shared.putBool(True)

                    while self.Line_Shared.getBool() == True:
                        yield self.state

                        if not self.Track_Share.getBool():
                            break

                    if not self.Track_Share.getBool():
                        self.state = S0
                        continue

                self.L_Controller.setpt(0)
                self.R_Controller.setpt(0)
                self.state = S8

            elif self.state == S8:

                # Reset PI controllers
                self.L_Controller.reset()
                self.R_Controller.reset()

                # Turn 50 degrees clockwise
                heading_start = self.imu.euler()[0]*3.14159/180
                heading, yawRate = self.imu.read_imu(heading_start)

                while heading > -45*3.14159/180:

                    if heading > -30*3.14159/180:
                        self.L_Controller.setpt(7)
                        self.R_Controller.setpt(-7)
                    else:
                        self.L_Controller.setpt(1)
                        self.R_Controller.setpt(-1)

                    yield self.state

                    if not self.Track_Share.getBool():
                        break
                    heading, yawRate = self.imu.read_imu(heading_start)

                if not self.Track_Share.getBool():
                    self.state = S0
                    continue

                # Reset PI controllers
                self.L_Controller.reset()
                self.R_Controller.reset()

                # Move backward 0.39 m
                L_start = self.L_Enc.get_position()
                R_start = self.R_Enc.get_position()
                distance = 0

                self.L_Controller.setpt(-10)
                self.R_Controller.setpt(-10)

                while distance > -0.375:
                    yield self.state

                    if not self.Track_Share.getBool():
                        break
                    distance = self.r/2*(
                        self.L_Enc.get_position() - L_start +
                        self.R_Enc.get_position() - R_start)

                if not self.Track_Share.getBool():
                    self.state = S0
                    continue

                # Reset PI controllers
                self.L_Controller.reset()
                self.R_Controller.reset()

                # Turn 50 degrees counterclockwise
                heading_start = self.imu.euler()[0]*3.14159/180
                heading, yawRate = self.imu.read_imu(heading_start)

                while heading < 40*3.14159/180:

                    if heading < 30*3.14159/180:
                        self.L_Controller.setpt(-7)
                        self.R_Controller.setpt(7)
                    else:
                        self.L_Controller.setpt(-1)
                        self.R_Controller.setpt(1)

                    yield self.state

                    if not self.Track_Share.getBool():
                        break
                    heading, yawRate = self.imu.read_imu(heading_start)

                if not self.Track_Share.getBool():
                    self.state = S0
                    continue

                # Stop
                self.L_Controller.setpt(0)
                self.R_Controller.setpt(0)
                self.L_Controller.reset()
                self.R_Controller.reset()
                self.L_Shared.putBool(False)
                self.R_Shared.putBool(False)
                self.Track_Share.putBool(False)
                self.state = S1

            yield self.state