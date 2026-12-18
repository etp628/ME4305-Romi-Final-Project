---
layout: default
title: Autonomous Romi Robot
---

# Autonomous Romi Robot

**ME 4305 Final Project**

[View the project code on GitHub](https://github.com/K0azord/ME4305-Romi-Final-Project)

## Project Overview

The goal of this project was to program an autonomous Romi robot to
complete a game track as quickly and consistently as possible. To make its way through
the course, Romi used line following, lane changing, encoder-based
distance measurements, IMU-guided turns, and bump-sensor detection.

Our team developed and tuned the robot's hardware and software so that
these behaviors could work together throughout the track.

## Our Strategy

Romi navigates the track through maneuvers controlled by a
track task. The task activates other behaviors and uses sensor readings
or completed movements to determine when to move to the next stage.

1. **Lane change:** Romi begins by following the line. After 15 line-following
   updates, it uses the IMU and wheel encoders to perform a lane change.
   The robot estimates its sideways displacement and reverses its commanded
   yaw direction partway through the maneuver.

2. **Line following and garage entry:** After the lane change, Romi
   follows the line until the line-following task detects an all-white
   region, an all-black region, or an invalid line position. It then
   performs a short clockwise turn, drives forward a measured distance,
   and makes a larger clockwise turn before driving toward the garage wall.

3. **Garage exit:** When a bump sensor detects contact with the wall,
   Romi stops its approach, backs away, and turns counterclockwise.
   It then follows the line until the line-following task detects a
   stopping condition.

4. **Cup maneuver:** Romi uses a sequence of encoder-measured distances
   and IMU-guided turns to navigate the cup portion of the course.
   This sequence is intended to push the cup toward the desired circle
   and bring Romi back toward the line.

5. **Loop:** Romi resumes line following and records its heading after
   traveling a specified distance. After traveling farther around the loop,
   it compares its current heading with the saved heading. When the two
   headings match within the programmed tolerance, Romi drives straight
   for a fixed distance and then resumes line following.

6. **Slalom and return:** Romi continues following the line through the
   next section of the course. Once line following ends, it turns
   clockwise, backs up a measured distance, and makes a final
   counterclockwise turn before stopping.

The track strategy combines sensor-based decisions with predetermined
distances and angles. The line and bump sensors identify features of
the course, while the encoders and IMU guide movements where Romi
cannot rely on the line.

## Hardware and Sensors

### STM32 Nucleo-L476RG Microcontroller

The STM32 Nucleo runs the MicroPython program and coordinates the
robot's sensors, motor drivers, and control tasks.

### Inertial Measurement Unit (IMU)

The IMU provides heading and yaw-rate information. Romi uses heading
changes to control turns and uses yaw-rate feedback during the lane
change. The IMU is especially useful when Romi is moving away from
the line.

### Pololu Bump Sensors

Six bump switches connect to the microcontroller and detect physical
contact. During the garage maneuver, the robot drives forward until a
switch is activated. That event tells the track task to end the approach
and begin the exit maneuver.

### Pololu QTR Reflectance Sensors

Romi uses 13 reflectance-sensor channels to detect the line beneath it.
The sensors measure reflected infrared light, and the readings are
normalized using black and white calibration values.

The software combines the readings to calculate a **centroid**, which
estimates the line's position relative to the center of the sensor array.
The line-following task uses this position to adjust the wheel-speed
requests.

### Wheel Encoders

An encoder on each wheel measures wheel rotation. The software uses
encoder position to estimate travel distance and uses encoder data in
the wheel-speed feedback system.

## Software and Control

The robot's MicroPython program is divided into cooperative tasks. Each
task has a specific responsibility, and the scheduler runs them
repeatedly so that sensing, control, and track navigation can work
together.

| Task | Responsibility |
| --- | --- |
| Track task | Controls the overall sequence of course maneuvers. |
| Lane-change task | Guides Romi through the initial lane change. |
| Line-following task | Uses QTR readings to generate wheel-speed requests. |
| Left and right motor tasks | Update encoder data and control each motor. |
| User task | Handles user input, starts the track run, and sets controller parameters. |

The tasks communicate through shared objects and controller objects.
For example, the track task enables line following and provides a base
speed. The line-following task then calculates a speed request for each
wheel, and the motor tasks act on those requests.

### State Transitions

The track task uses a **finite-state machine** to organize the run.
Each state represents a stage of the course, and a sensor event or
completed maneuver advances the robot to the next state.

| State | Action | Transition |
| --- | --- | --- |
| S0–S1 | Initialize the robot and wait. | A start command enables the track run. |
| S2 | Perform the lane change. | The lane-change task finishes. |
| S3 | Follow the line. | The line-following task detects a stopping condition. |
| S4 | Turn, drive, and approach the garage wall. | A bump sensor detects contact. |
| S5 | Back away, turn, and follow the line. | The line-following task detects a stopping condition. |
| S6 | Perform a sequence of measured movements and turns. | The final programmed distance is reached. |
| S7 | Follow the line and check for a return to a saved heading. | The line-following sequence ends. |
| S8 | Complete the final turn-and-reverse sequence. | The last turn is completed and the robot stops. |

The track task can also return to its initialization state when the
track-enable flag is cleared.

### Steering and Line Following

During line following, the QTR readings are converted into a centroid.
The centroid indicates how far the line is from the center of the
sensor array.

The line-following task multiplies this position by a proportional
gain to calculate a steering correction. It then subtracts the
correction from one wheel's base-speed request and adds it to the
other wheel's request:

- **Left wheel request:** base speed − steering correction
- **Right wheel request:** base speed + steering correction

The difference in wheel speeds causes Romi to turn. As the line moves
toward the center of the sensor array, the correction becomes smaller.

### Lane-Change Control

The lane-change task starts with line following. It then uses a desired
yaw rate and feedback from the IMU to produce different wheel-speed
requests.

During the maneuver, the program estimates sideways displacement using
wheel velocities, heading change, and elapsed time. At the first
displacement threshold, the desired yaw direction reverses. At the
second threshold, the lane-change task ends and returns control to
the track task.

### Motor Control

Each wheel has its own encoder, motor task, observer, and
proportional-integral (PI) controller.

The encoder measures wheel rotation. An observer uses encoder position
and applied motor voltage to estimate the motor state, including wheel
velocity. The PI controller compares the requested wheel speed with the
estimated speed and calculates a voltage command to reduce the error.

The motor task converts the voltage command into motor effort. The
controller limits its voltage request to the assumed ±9 V supply and
uses anti-windup logic to help prevent the integral term from growing
excessively while the output is saturated.

The control process can be summarized as:

**Sensor reading → steering decision → wheel-speed requests → PI motor
controllers → motor effort → updated sensor feedback**

### Distance and Heading Control

For straight movements away from the line, the track task calculates
distance from the change in left and right encoder positions and the
configured wheel radius.

For turns, the task records the starting IMU heading and monitors the
change in heading. Several turns use a higher speed initially and a
lower speed near the target angle, allowing Romi to approach the
desired heading more slowly.

## System Diagrams

The diagrams below show how Romi's tasks communicate and how the
individual state machines control the robot's behavior. Together, they
show how user input and sensor feedback are translated into movements
throughout the course.

### Overall Task Diagram

![Diagram showing communication between the Romi software tasks](images/task-diagram.png)

*Figure 1. Communication between the user, track, line-following,
lane-change, and motor tasks.*

Figure 1 shows how the six scheduled tasks communicate. The user task
starts the track task, which coordinates the course by enabling and
disabling the lane-change, line-following, and motor tasks.

All six tasks are configured with a period of 20 ms. The track task has
the highest priority, the two motor tasks have the next highest priority,
and the remaining tasks have a lower priority. Shared variables allow
tasks to communicate when a maneuver should start or stop.

### Track Task State Diagram

![Track task state diagram](images/track-state-diagram.png)

*Figure 2. Track task states and transitions for the overall course.*

The track task controls the overall sequence of maneuvers. After a start
command, it enables the lane-change task and then progresses through
line following, the garage, the cup maneuver, the loop, and the final
backup maneuver.

The task uses shared flags, wheel-encoder positions, IMU heading, and
bump-sensor readings to determine when maneuvers are complete. If the
track-enable flag is cleared during a maneuver, the task returns to its
initialization state.

### Line-Following Task State Diagram

![Line-following task state diagram](images/line-state-diagram.png)

*Figure 3. Line-following task states.*

The line-following task waits until it is enabled, then reads and
normalizes the QTR sensor values. It calculates a centroid to estimate
the line's position and uses that centroid to adjust the left and right
wheel-speed requests.

The task repeats the sensor-reading and motor-adjustment steps while a
valid line is detected. All-white readings, all-black readings, or an
invalid centroid cause the task to end the current line-following segment.

### Lane-Change Task State Diagram

![Lane-change task state diagram](images/lane-state-diagram.png)

*Figure 4. Lane-change task states and displacement thresholds.*

The lane-change task initially follows the line for 15 steering
updates. It then uses IMU heading and wheel-encoder velocities to
estimate Romi's lateral displacement.

A proportional yaw controller adjusts the wheel-speed requests during
the maneuver. At an estimated displacement of 84 mm, the task reverses
the desired yaw direction. It ends the maneuver at an estimated
displacement of 168 mm.

### Motor Task State Diagram

![Motor task state diagram](images/motor-state-diagram.png)

*Figure 5. States used by each motor task.*

Each wheel has a motor task that waits for an enable flag, initializes
the encoder and observer, and updates the motor command. During
closed-loop operation, the PI controller uses estimated wheel velocity
to calculate motor effort.

The motor task also supports response-data collection for motor tests.
It can record 60 samples of time, position, measured velocity, estimated
velocity, and voltage before passing the data to the user task.

### User Task State Diagram

![User task state diagram](images/user-state-diagram.png)

*Figure 6. User interface task states and available commands.*

The user task provides an interface for starting and testing Romi.
Through the menu, the user can adjust settings such as motor speed,
controller gains, and control mode. The interface also supports motor
tests and line-following operation.

Pressing the onboard button starts the track task. During a track run,
another button press resets the relevant shared flags and stops the
motor tasks.

## Testing and Results

The first stage of testing focused on tuning the distances and angles
used in Romi's measured movements. Once the robot could perform the
maneuvers, the team ran repeated trials to improve consistency.

The next goal was to increase speed while maintaining reliable
performance. We adjusted the speed of individual sections and tested
whether Romi could still follow the line, complete its turns, and
transition between maneuvers consistently.

[Add your official result and any specific trial results after the
demonstration. Include plots or scheduler profiler results if they
help support a claim.]

## Demonstration Videos

### Official Run

[Add a link or embed the official run. Explain what the viewer should
watch for and what Romi completed.]

### Additional Trials

[Add links to additional recorded trials. Describe what they show
about the robot's performance and repeatability.]

## Challenges and Improvements

One challenge was finding a speed that allowed Romi to complete the
course quickly while still responding reliably to its sensors. Because
sensor readings and control updates occur at discrete intervals, the
robot travels farther between updates at higher speeds. This can affect
how precisely it responds to a line, reaches a heading, or detects
contact.

We tuned the speeds and maneuver thresholds through repeated trials,
balancing faster travel with consistent navigation.

[Add any limitations that remained in the final demonstration and
specific improvements you would make with more time.]

## Team and Contributions

- **Koen Graue:** Code, wiring, and theory
- **Ethan Tekawa-Pon:** Code, wiring, and theory
