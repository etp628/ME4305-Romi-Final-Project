from Task_User_Class import TaskUser
from Task_Motor_Class import TaskMotor
from Task_Lane_Class import TaskLane
from Task_Line_Class import TaskLine
from Task_Track_Class import Track
from Motor_Driver_Class import Motor
from Encoder_Class import Encoder
from IMU_Class import IMU
from Line_Sensor_Class import LineSensor
from Bump_Sensor_Class import BumpSensor
from Closed_Loop_Class import ClosedLoop
from Share_Class import Share
from pyb import Pin, Timer, ADC, I2C
import cotask
import os
import gc

pwm_tim = Timer(2, freq = 20000) #Motor Timer
left_motor = Motor(Pin.cpu.B11, Pin.cpu.B5, Pin.cpu.B2, pwm_tim, 4) #Left Motor Variables
right_motor = Motor(Pin.cpu.B3, Pin.cpu.A10, Pin.cpu.B10, pwm_tim, 2) #Right Motor Variables
left_enc_tim = Timer(1, period=0xFFFF, prescaler=0) #Left Encoder Timer
right_enc_tim = Timer(3, period=0xFFFF, prescaler=0) #Right Encoder Timer
left_encoder = Encoder(left_enc_tim, Pin.cpu.A8,Pin.cpu.A9) #Left Encoder Variables
right_encoder = Encoder(right_enc_tim, Pin.cpu.B4,Pin.cpu.C7) #Right Encoder Variables
imu_reset = Pin(Pin.cpu.C9, Pin.OUT_PP, value=1)
i2c = I2C(1, I2C.CONTROLLER, baudrate=100000)
imu = IMU(i2c)
qtr_tim = Timer(4, freq=1000) #QTR Sampling Timer
qtr_adc = [
    ADC(Pin.cpu.A0),  # CH1
    ADC(Pin.cpu.B0),  # CH2
    ADC(Pin.cpu.A4),  # CH3
    ADC(Pin.cpu.A1),  # CH4
    ADC(Pin.cpu.C1),  # CH5
    ADC(Pin.cpu.C0),  # CH6
    ADC(Pin.cpu.C2),  # CH7
    ADC(Pin.cpu.C3),  # CH8
    ADC(Pin.cpu.A6),  # CH9
    ADC(Pin.cpu.C5),  # CH10
    ADC(Pin.cpu.C4),  # CH11
    ADC(Pin.cpu.B1),  # CH12
    ADC(Pin.cpu.A7)   # CH13
]
qtr_odds = Pin(Pin.cpu.B6, Pin.OUT_PP, value=0)
qtr_evens = Pin(Pin.cpu.B7, Pin.OUT_PP, value=0)

bmp = [
    Pin(Pin.cpu.B15, Pin.IN, Pin.PULL_UP),
    Pin(Pin.cpu.B14, Pin.IN, Pin.PULL_UP),
    Pin(Pin.cpu.B13, Pin.IN, Pin.PULL_UP),
    Pin(Pin.cpu.C8, Pin.IN, Pin.PULL_UP),
    Pin(Pin.cpu.C6, Pin.IN, Pin.PULL_UP),
    Pin(Pin.cpu.B12, Pin.IN, Pin.PULL_UP)
]
bump_sensor = BumpSensor(bmp)

right_share = Share(False)
left_share = Share(False)
line_share = Share(False)
track_share = Share(False)
lane_share = Share(False)
right_controller = ClosedLoop()
left_controller = ClosedLoop()

gc.collect()
print("Free RAM:", gc.mem_free())

right_task = TaskMotor(right_motor, right_encoder, right_share, right_controller, line_share, lane_share)
left_task = TaskMotor(left_motor, left_encoder, left_share, left_controller, line_share, lane_share)
line_sensor = LineSensor(qtr_adc, qtr_odds, qtr_evens, qtr_tim)
line_task = TaskLine(line_sensor, line_share, right_controller, left_controller, imu, left_encoder, right_encoder)
lane_task = TaskLane(line_sensor, lane_share, right_controller, left_controller, imu, left_encoder, right_encoder)
user_task = TaskUser(right_share, left_share, right_controller, left_controller, line_share, lane_task, track_share, line_task)
track_task = Track(track_share, line_share, lane_share, left_share, right_share, left_controller, right_controller, imu, left_encoder, right_encoder, bump_sensor)
left_motor.disable()
right_motor.disable()

# IMU Calibration
imu.resign()

try:
    if os.stat("imu_calibration.json")[6] == 0:
        raise ValueError("Empty IMU calibration file")

    imu_calibration = imu.load_calibration("imu_calibration.json")
    imu.write_calibration(imu_calibration["profile"])
    print("IMU Calibration Loaded")

except (OSError, ValueError, KeyError, TypeError):
    print("IMU Calibration Not Found or Invalid")
    imu.calibrate()

# Line Sensor Calibration
try:
    if os.stat("line_calibration.json")[6] == 0:
        raise ValueError("Empty Line calibration file")

    line_calibration = line_sensor.load_calibration("line_calibration.json", list(range(1, 14)), 500)
    line_sensor.white_avg = line_calibration["white"]
    line_sensor.black_avg = line_calibration["black"]
    
    print("Line Calibration Loaded")

except (OSError, ValueError, KeyError, TypeError):
    print("Line Calibration Not Found or Invalid")
    line_sensor.calibrate()

left_motor.enable()
right_motor.enable()

cotask.task_list.append(cotask.Task(left_task.test(), name="Left Motor Test", 
                                    priority=2, period=20, profile=True))
cotask.task_list.append(cotask.Task(right_task.test(), name="Right Motor Test",
                                    priority=2, period=20, profile=True))
cotask.task_list.append(cotask.Task(user_task.run(), name="User Run",
                                    priority=1, period=20, profile=True))
cotask.task_list.append(cotask.Task(lane_task.change(), name="Change Lane",
                                    priority=1, period=20, profile=True))
cotask.task_list.append(cotask.Task(track_task.Go(), name="Track Run",
                                    priority=3, period=20, profile=True))
cotask.task_list.append(cotask.Task(line_task.follow(), name="Follow Line",
                                    priority=1, period=20, profile=True))
try:
    while(True):
        cotask.task_list.pri_sched()
except KeyboardInterrupt:
    left_motor.set_effort(0)
    right_motor.set_effort(0)
    left_motor.disable()
    right_motor.disable()
    print("Program terminated")
    print(cotask.task_list.profile())