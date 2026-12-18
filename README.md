# ME 4305 Romi Final Project

## Project Overview

This project contains the MicroPython software for an autonomous Romi
robot designed to complete the ME 4305 final game track. Romi uses
line following, a lane change, encoder-based distance measurements,
IMU-guided turns, and bump sensors to navigate the course.

## Project Portfolio

[View the Romi project portfolio](https://github.com/etp628/ME4305-Romi-Final-Project)

The portfolio explains our track strategy, control system, task
structure, and demonstration results.

## Hardware and Software

- Romi robot with an STM32 Nucleo-L476RG microcontroller
- MicroPython firmware
- Left and right motors with encoders
- IMU
- 13-channel QTR reflectance sensor array
- Bump sensors
- A serial connection for the user interface and calibration

## Important Files

- `main.py`: Creates the hardware and software objects, loads or performs
  calibration, and configures the task scheduler.
- `Task_Track_Class.py`: Coordinates the sequence of course maneuvers.
- `Task_Line_Class.py`: Reads the QTR sensors and controls line following.
- `Task_Lane_Class.py`: Controls the initial lane-change maneuver.
- `Task_Motor_Class.py`: Updates encoder readings and controls each motor.
- `Task_User_Class.py`: Provides the user interface and handles starting,
  testing, and adjusting settings.
- `Line_Sensor_Class.py`: Reads and calibrates the QTR sensor array.
- `IMU_Class.py`: Communicates with and calibrates the IMU.
- `Encoder_Class.py`: Reads wheel position and velocity.
- `Bump_Sensor_Class.py`: Checks the bump switches for contact.
- `Motor_Driver_Class.py`: Controls motor effort.
- `Closed_Loop_Class.py`: Implements the motor PI controller.
- `Observer_Class.py`: Estimates motor states for velocity feedback.
- `Share_Class.py`: Provides shared values used by the tasks.

## Setup

1. Install the compatible MicroPython firmware on the Nucleo.
2. Upload the project Python files and required dependencies to the
   microcontroller. The program uses `cotask` and `ulab`, in addition
   to the modules included with the project.
3. Connect the motors, encoders, IMU, QTR array, and bump sensors using
   the pin assignments in `main.py`.
4. Connect to the board's serial interface. 
5. On startup, the program attempts to load `imu_calibration.json` and
   `line_calibration.json`. If either file is missing or invalid, follow
   the calibration prompts.

## Running the Track

1. Power the robot and allow the program to initialize.
2. Place Romi at the starting checkpoint with the line sensors aligned
   for the initial maneuver.
3. Press the blue onboard button to start the track sequence.
4. To stop and reset the track run, press the button again.

## Team

- Koen Graue
- Ethan Tekawa-Pon
