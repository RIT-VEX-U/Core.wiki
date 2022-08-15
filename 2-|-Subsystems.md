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

Both functions also have an optional parameter called `power`, and refers to how the joystick is scaled to the motors. The higher the power is, the more control you have over low-speed maneuvers. Because the scaling is non-linear, it may feel weird to those who aren't used to it.

<u>_Method Signatures_</u>
```C++
void drive_tank(double left, double right, int power=1);
void drive_arcade(double forward_back, double left_right, int power=1);
```

<u>_Usage Examples_</u>
```C++
drive_system.drive_tank(controller.Axis3.position() / 100.0, controller.Axis2.position() / 100.0);
drive_system.drive_arcade(controller.Axis3.position() / 100.0, controller.Axis1.position() / 100.0);
```

#### Autonomous
TankDrive has five different function for controlling the robot autonomously: `drive_forward()`, `turn_degrees()`, `drive_to_point()`, `turn_to_heading()` and `pure_pursuit()`.

In order to use any of these, TankDrive requires a tuned Odometry object when initialized. See [Odometry](https://github.com/RIT-VEX-U/Core/wiki/2-%7C-Subsystems#odometry) below and [Robot Tuning](https://github.com/RIT-VEX-U/Core/wiki/4-%7C-Robot-Tuning#odometry) for instructions how to set these up.

<u>_Relative Motion_</u> (`drive_forward()` and `turn_degrees()`) - The robot will drive X inches forward, relative to it's current position, or turn X degrees relative to it's current rotation. Relative position functions are easier to program and understand, but can be inaccurate over time due to error buildup over multiple maneuvers.

<u>_Absolute Motion_</u> (`drive_to_point()`, `turn_to_heading()` and `pure_pursuit()`) - The robot will drive to a specified point on the field (x,y), or turn to an absolute heading relative to the field (90 degrees forwards, positive counter-clockwise). This requires extra tuning, but will be much more accurate over multiple maneuvers. Pure pursuit allows for smooth turning and can save time over a stop-turn-continue approach, but is difficult to tune without a GUI path visualizer.

<u>_Method Signatures_</u>
```C++
bool drive_forward(double inches, MotionController &motion, directionType dir);
bool turn_degrees(double degrees, MotionController &motion);
bool drive_to_point(double x, double y, MotionController &motion, vex::directionType direction=vex::directionType::fwd);
bool turn_to_heading(double heading_deg, MotionController &motion);
bool pure_pursuit(std::vector<PurePursuit::hermite_point> path, double radius, MotionController &motion, double res, directionType dir=fwd);
```

<u>_Usage Examples_</u>
```C++
drive_system.drive_forward(12, drive_motion_controller, directionType::fwd);
drive_system.turn_degrees(90, turn_motion_controller);
drive_system.drive_to_point(24, 48, drive_motion_controller, directionType::fwd);
drive_system.turn_to_heading(180, turn_motion_controller);

std::vector<PurePursuit::hermite_point> path = {
    {.x=0, .y=0, .dir=deg2rad(90), .mag=12},
    {.x=24, .y=24, .dir=deg2rad(90), .mag=12}
};
drive_system.pure_pursuit(path, 12, drive_motion_controller, 20, directionType::fwd)
```

All of the functions run asynchronously, meaning when called it will immediately exit with a status of whether or not the movement has completed. These autonomous functions are generally run through a manager, such as the [GenericAuto Class](https://github.com/RIT-VEX-U/Core/wiki/3-%7C-Utilites#generic-auto) (or the under development ACS system). For testing purposes, you can call them in a loop.

<u>_Usage Examples_</u>
```C++
GenericAuto auto1;
auto1.add([](){ return drive_system.drive_to_point(12, 12, drive_motion_controller, directionType::fwd); });
auto1.run();

// OR

while ( drive_system.drive_to_point(12, 12, drive_motion_controller, directionType::fwd) == false )
{
    vexDelay(50); // Required delay for PID loop to function
}
```

## Mecanum Drive

## Odometry

## Lift

## Custom Encoders