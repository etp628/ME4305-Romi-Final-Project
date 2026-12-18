from micropython import const
from struct import calcsize, unpack_from
from time import ticks_ms, ticks_diff
import json

class IMU:
    DEV_ADDR = const(0x28)
    CONFIG_MODE = const(0x00)
    IMU_MODE = const(0x08)


    class reg:
        EUL_HEADING_MSB = (const(0x1B), b"<B")
        EUL_HEADING_LSB = (const(0x1A), b"<B")
        EUL_HEADING = (const(0x1A), b"<h")
        EUL_DATA_ALL = (const(0x1A), b"<hhh")

        GYR_Z = (const(0x18), "<h")
        CALIB_STAT = (const(0x35), "<B")
        OPR_MODE = (const(0x3D), "<B")
        CALIB_PROFILE = const(0x55)
        AXIS_MAP_CONFIG = (const(0x41), "<B")
        AXIS_MAP_SIGN = (const(0x42), "<B")     

    def __init__(self, i2c):
        self._i2c = i2c
        self._buf = bytearray((0 for n in range(22)))

    
    def calibration_status(self):
        status = self._read_reg(self.reg.CALIB_STAT)[0]

        sys = (status >> 6) & 0x03
        gyro = (status >> 4) & 0x03
        accel = (status >> 2) & 0x03
        mag = status & 0x03

        return (sys, gyro, accel, mag)

    
    def read_calibration(self):
        self.set_mode(self.CONFIG_MODE)

        self._i2c.mem_read(self._buf, self.DEV_ADDR,
                           self.reg.CALIB_PROFILE)

        self.set_mode(self.IMU_MODE)

        return list(self._buf)

    def write_calibration(self, profile):
        if len(profile) != 22:
            raise ValueError("Calibration must contain 22 bytes")

        self.set_mode(self.CONFIG_MODE)

        self._i2c.mem_write(bytes(profile), self.DEV_ADDR,
                            self.reg.CALIB_PROFILE)

        self.set_mode(self.IMU_MODE)
    
    def validate_calibration(self, calibration):
        profile = calibration["profile"]

        if calibration["mode"] != self.IMU_MODE:
            raise ValueError("Invalid calibration mode")

        if calibration["axis_config"] != 0x21:
            raise ValueError("Invalid axis configuration")

        if calibration["axis_sign"] != 0x01:
            raise ValueError("Invalid axis sign")

        if len(profile) != 22:
            raise ValueError("Calibration must contain 22 bytes")

        for value in profile:
            if type(value) != int or not 0 <= value <= 255:
                raise ValueError("Invalid calibration byte")

        return calibration

    def save_calibration(self, filename, calibration):
        self.validate_calibration(calibration)

        with open(filename, "w") as file:
            json.dump(calibration, file)

    def load_calibration(self, filename):
        with open(filename, "r") as file:
            calibration = json.load(file)

        self.validate_calibration(calibration)
        return calibration


    def wait(self, duration):
        start_time = ticks_ms()
        while ticks_diff(ticks_ms(), start_time) < duration:
            pass

    def _read_reg(self, reg):
        length = calcsize(reg[1])
        buf = memoryview(self._buf)[:length]
        self._i2c.mem_read(buf, self.DEV_ADDR, reg[0])

        return unpack_from(reg[1], buf)
    
    def set_mode(self, mode):
        self._i2c.mem_write(mode, self.DEV_ADDR, self.reg.OPR_MODE[0])

        if mode == self.CONFIG_MODE:
            self.wait(25)
        else:
            self.wait(10)

    def euler(self):
        head, roll, pitch = self._read_reg(IMU.reg.EUL_DATA_ALL)
        return (head/16, roll/16, pitch/16)

    def yaw_rate(self):
        gyro = self._read_reg(self.reg.GYR_Z)[0]
        return gyro / 16

    def resign(self):
        self.set_mode(self.CONFIG_MODE)
        self._i2c.mem_write(0x21, self.DEV_ADDR, self.reg.AXIS_MAP_CONFIG[0])
        self._i2c.mem_write(0x01, self.DEV_ADDR, self.reg.AXIS_MAP_SIGN[0])
        self.set_mode(self.IMU_MODE)

    def calibrate(self):
        self.set_mode(self.IMU_MODE)

        print("Starting IMU Calibration")
        print("Keep the IMU still to calibrate the gyroscope.")
        print("Place the IMU in six different orientations to calibrate the accelerometer.")    

        while True:
            sys, gyr, acc, mag = self.calibration_status()      

            print("Gyro:", gyr, "Accel:", acc)

            if gyr == 3 and acc == 3:
                print("Calibration Complete")  
                break
           
            self.wait(500)

        calibration = {
            "mode": self.IMU_MODE,
            "axis_config": 0x21,
            "axis_sign": 0x01,
            "profile": self.read_calibration()
        }

        self.validate_calibration(calibration)
        print("Calibration Validated")

        self.save_calibration("imu_calibration.json", calibration)
        print("IMU Calibration Saved")

    def read_imu(self, heading_start):
        heading = self.euler()[0]
        yaw_rate = self.yaw_rate()

        heading_rad = heading * 3.14159 / 180
        yaw_rate_rad = yaw_rate * 3.14159 / 180
        heading_rad_wrapped = (-heading_rad + heading_start + 3.14159) % (2*3.14159) - 3.14159

        return heading_rad_wrapped, yaw_rate_rad