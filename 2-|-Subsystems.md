## Tank Drive
[header](https://github.com/RIT-VEX-U/Core/blob/master/include/subsystems/tank_drive.h) | [source](https://github.com/RIT-VEX-U/Core/blob/master/src/subsystems/tank_drive.cpp) 

This is the most common and simplest style of robot drivetrain. It uses 2 sets of motors (left and right), and uses a method called skid-steering for turning. This class handles both the operator control and autonomous control of the drivetrain.

#### Object Creation
```C++
// src/robot-config.cpp
TankDrive drive_system(left_motor_group, right_motor_group, robot_config, &odometry);
```

#### Opcontrol
This class provides two ways of driving the robot with a controller: Tank drive and Arcade drive. Drivers can choose what they're most comfortable with.

_<u>Tank Drive</u>_ -  The left joystick controls the left-side motors, and the right joystick controls the right-side motors

_<u>Arcade Drive</u>_ - Acts somewhat to how modern racing video games are controlled. The left joystick controls the forward / backward speed, and the right joystick controls turning left / right. 

```C++
/* Tank Drive */   drive_system.drive_tank(controller.Axis3.position() / 100.0, controller.Axis2.position() / 100.0);
/* Arcade Drive */ drive_system.drive_arcade(controller.Axis3.position() / 100.0, controller.Axis1.position() / 100.0);
```

#### Autonomous
TankDrive has five different function for controlling the robot autonomously: `drive_forward()`, `turn_degrees()`, `drive_to_point()`, `turn_to_heading()`, and `pure_pursuit()`.

In order to use any of these, TankDrive requires a tuned Odometry object when initialized. See [Odometry](https://github.com/RIT-VEX-U/Core/wiki/2-%7C-Subsystems#odometry) below and [Robot Tuning](https://github.com/RIT-VEX-U/Core/wiki/4-%7C-Robot-Tuning#odometry) for instructions how to set these up.

## Mecanum Drive

## Odometry

## Lift

## Custom Encoders