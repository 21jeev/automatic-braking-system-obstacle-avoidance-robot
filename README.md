# Automatic Braking System Integrated with Obstacle Avoidance

A four-wheel-drive Arduino robot that slows down, brakes automatically, scans left and right with a servo,
and turns toward the side with more free space. Mini project, Department of ECE, CMR Institute of Technology, Bengaluru.

![Prototype](./prototype.jpg)

## Features
- Two-stage braking: slows down at 50 cm and brakes at 30 cm
- Median filter on the ultrasonic readings and a "lost echo" rule for soft or angled surfaces
- Servo scan of four angles, then a turn toward the side with more room
- Full 180 degree turn when both sides are blocked
- Rotates in small steps and stops in the middle of the gap it finds
- Smooth speed changes to reduce current spikes from the motors

## Hardware
| Part | Details |
|---|---|
| Controller | Arduino Uno R3 |
| Motor driver | L293D motor shield (Adafruit Motor Shield v1 style) |
| Motors | 4 x BO motors, 300 RPM, with wheels |
| Sensor | HC-SR04 ultrasonic sensor |
| Servo | SG90 micro servo (carries the sensor) |
| Power | 2 x 18650 Li-ion cells (7.4 V) |

## Wiring
| Part | Connection |
|---|---|
| HC-SR04 VCC / GND | 5V / GND |
| HC-SR04 Trig | A2 |
| HC-SR04 Echo | A3 |
| SG90 servo | SER1 header (Arduino pin 10) |
| Motors | M1 front-left, M2 rear-left, M3 rear-right, M4 front-right |
| Battery | EXT_PWR terminal of the shield |

![Circuit diagram](./circuit_diagram.png)

## How it works
1. Measure the distance ahead (median of the last three readings).
2. Above 50 cm: drive normally. Between 30 and 50 cm: slow down.
3. At 30 cm or less: stop, reverse for a moment, then scan both sides with the servo.
4. Turn toward the side with more room (180 degrees if both sides are blocked) and rotate until the front is clear.

More diagrams are in the `images` folder: block diagram, flowcharts, sensor timing and servo scan angles.

## How to run
1. Install the Arduino IDE.
2. In the Library Manager, install the **Adafruit Motor Shield library** (it provides `AFMotor.h`).
3. Open `code/obstacle_avoidance_robot/obstacle_avoidance_robot.ino`.
4. Set `CALIBRATE_MODE` to 1, upload, and change `TURN_90_MS` until the robot makes a 90 degree turn. Set `FLIP_TURN` to 1 if it turns away from the open side. Then set `CALIBRATE_MODE` back to 0 and upload again.
5. `code/sensor_servo_test/sensor_servo_test.ino` tests the sensor and servo alone (open the Serial Monitor at 9600 baud).

## Limitations
- One ultrasonic sensor sees only a narrow cone, so thin objects such as chair legs can be missed.
- Soft surfaces and sharply angled walls give weak echoes.
- No rear sensor, so the short reverse movement is blind.
- Turns are timed, so they change a little with battery charge and floor grip.

## Project report
## Project Report

[📄 View / Download Project Report](./Automatic_Braking_System_Mini_Project_Report_Final.pdf)

## Team
- Yuvaraj B.R (O-57)
- Vishnu M (O-58)
- Sujay Kambar (O-59)
- Jeevan S (O-60)

Guide: Prof. Ashutosh Srivastav, Assistant Professor, Department of ECE, CMRIT

## Demo
V## Project Demonstration

[▶ Watch the ABS Robot Demo Video] https://drive.google.com/file/d/12x55xSRzg_T2MQ0qEimY5-fbPDIOYif3/view?usp=sharing
