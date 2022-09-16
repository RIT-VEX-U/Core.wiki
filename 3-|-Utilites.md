# Vector2D
[Header](https://github.com/RIT-VEX-U/Core/blob/master/include/utils/vector.h) | [Source](https://github.com/RIT-VEX-U/Core/blob/master/src/utils/vector.cpp)

This is an object representation of a 2-dimensional vector. It offers easy vector math and transformation between cartesian and polar coordinates.

#### Object Creation
```C++
Vector my_vec_polar(deg2rad(90), 5); // (angle, mag) representation
// OR
point_t my_point = {.x=0, .y=5};
Vector my_vec_cart(my_point); // (x,y) representation
```

#### Usage

_<u>Conversions</u>_ (`get_x()`, `get_y()`, `get_dir()`, `get_mag()`, `point()`) - Allows the user to convert out to vector components in either cartesian coordinates or polar coordinates, or straight to a cartesian point.

_<u>Math Operations</u>_ (`+`, `-`, `*`, `normalize()`) - Vector objects can directly be added, subtracted or multiplied (by a scalar) as if the were primitive types. Normalize will turn the vector into a 'unit vector' by scaling the magnitude down to 1.0.

_<u>Extra Utilities</u>_ (`deg2rad()`, `rad2deg()`) - simple one-liner functions to convert degrees->radians or radians->degrees.

_<u>Method Headers</u>_
```C++
double get_dir();
double get_mag();
double get_x();
double get_y();
Vector::point_t point();
Vector normalize();
Vector operator*(const double &x);
Vector operator+(const Vector &other);
Vector operator-(const Vector &other);
```
_<u>Usage Example</u>_
```C++
Vector new_vec = my_vec_cart + my_vec_polar;
Vector scaled_vec = new_vec * 5;
Vector unit_vec = new_vec.normalize();
double x=scaled_vec.get_x(), y=scaled_vec.get_y();
point_t p = scaled_vec.point();
```
# PID
[Header](https://github.com/RIT-VEX-U/Core/blob/master/include/utils/pid.h) | [Source](https://github.com/RIT-VEX-U/Core/blob/master/src/utils/pid.cpp)

PID is a method of closed-loop control, where the goal is to bring a variable to a target as fast as possible, without overshoot or undershoot. It can be used in robots for autonomous driving, lift control, and general subsystem automation; basically anywhere a sensor is used to control a motor.

_<u>Mathematic Expression</u>_   
PID stands for Proportional, Integral, and Derivative, and is defined as the following:

`Output = kP*error + kI*Integral[error] + kD*Derivative[error]`

where `error=sensor-target`, and `kP`, `kI` and `kD` must be tuned by the programmer. See [Robot Tuning | PID](https://github.com/RIT-VEX-U/Core/wiki/4-%7C-Robot-Tuning#pid-only) for information on tuning a PID loop.

#### Object Creation
```C++
pid_config_t my_pid_cfg = {
    .p=0.1,
    .i=0,
    .d=0.05
};
PID my_pid(my_pid_cfg);
```

#### Usage
_<u>Movement Initialization</u>_ (`reset()`, `set_target()`, `set_limits()`) - These functions are called once before the start of a movement. `reset()` will restart the internal timer and accumulated integral, while `set_target()` and `set_limits()` define where the movement will end and define the upper and lower clamp boundaries, respectively.

_<u>Calculations</u>_ (`update()`, `get()`, `is_on_target()`) - While running, `update()` should be called periodically with a delay. This updates the the PID loop with a new sensor value and performs a new calculation. After that, `get()` will return the calculation result. When the PID loop has finished it's movement, `is_on_target()` will return true. This happens when calculation output has been within +/- deadband of the target for a certain amount of time.

_<u>Method Headers</u>_
```C++
void reset();
void set_target(double target);
void set_limits(double lower, double upper);
void update(double sensorVal);
double get();
double get_target();
double get_error();
bool is_on_target();
```

_<u>Usage Example</u>_
```C++
my_pid.reset();
my_pid.set_target(5);
my_pid.set_limits(-1.0, 1.0);

while(true)
{
    my_pid.update(my_sensor.get());
    motor.spin(my_pid.get());

    if(my_pid.is_on_target())
    {
        break;
    }
    vexDelay(50); // delay MUST exist for integral to work!
}
```

# FeedForward
_[Note - this class is still under development and is subject to change.]_  
[Header](https://github.com/RIT-VEX-U/2021-2022-BIG/blob/motion_profile_dev/core/include/utils/feedforward.h)

Feed Forward is a method of open loop control. It uses characteristics of the robot to predict an output from a target without needing a sensor. It is often used alongside a PID loop for finer control over a movement, and helps with preventing under/overshoot.

_<u>Mathematic Expression</u>_  
`output = (kS * sgn(V)) + (kV * V) + (kA * A) + kG`

kS - Constant accounting for Static Friction - the minimum voltage required to get the motor moving  
kV - Velocity Constant - The voltage required to sustain a velocity 'V'  
kA - Acceleration Constant - The voltage required to accelerate by 'A'  
kG - Gravity Constant - (OPTIONAL) The voltage required to counteract gravity (in Lifts and Arms)
V - The movement's desired velocity  
A - The movement's desired acceleration

#### Object Creation
```C++
FeedForward::ff_config_t my_ff_cfg = {
    .kS = 0.04,
    .kV = 0.5,
    .kA = 0.1
};
FeedForward my_ff(my_ff_cfg);
```

#### Usage
A feedforward should almost never be used alone, so this example is only for demonstrating the class.

_<u>Method Headers</u>_
```C++
double calculate(double v, double a);
```
_<u>Usage Example</u>_
```C++
double vel = 5, accel = 2;
motor.spin(my_ff.calculate(vel, accel));
```
# Motion Profiles
_[Note - this class is still under development and is subject to change.]_  
TrapezoidProfile - [Header](https://github.com/RIT-VEX-U/2021-2022-BIG/blob/motion_profile_dev/core/include/utils/trapezoid_profile.h) | [Source](https://github.com/RIT-VEX-U/2021-2022-BIG/blob/motion_profile_dev/core/src/utils/trapezoid_profile.cpp)  
MotionController - [Header](https://github.com/RIT-VEX-U/2021-2022-BIG/blob/motion_profile_dev/core/include/utils/motion_controller.h) | [Source](https://github.com/RIT-VEX-U/2021-2022-BIG/blob/motion_profile_dev/core/src/utils/motion_controller.cpp)

There are many different methods of controlling motion via sensors: PID, TBH, Bang-Bang, Dead reckoning, etc. Motion Profiles are a complex and rewarding method, designed to accurate model the physics of a movement and the motor controlling that movement. Given a target, sensor reading, and tuning variables, a motion profile will predict the movement's total time, and position, velocity and acceleration at any point during that time. It will then use a combination Feedforward + PID controller to complete the movement to these specs.

#### Trapezoid Profile
![image](https://user-images.githubusercontent.com/12285261/190679098-327ac250-ab09-4f34-8016-8d846e78281f.png)

Implemented here is a Trapezoid profile, in which the name references the velocity/time graph for the movement, which looks like a trapezoid. It consists of a period of acceleration, followed by a constant (maximum) velocity, with a final deceleration down to 0. The position/time graph (as the integral of velocity), looks like an S.

The above graph is generated from a start position, end position, maximum velocity and maximum acceleration. The TrapezoidProfile class is what handles these calculations.

#### Motion Controller
The MotionController class is what the programmer will use to implement a motion profile. It will generate the path with the TrapezoidProfile class, and then feed the control loops to generate a motor output. At any point during the movement, it will poll the profile for a position, velocity and acceleration, which is fed into the control loop as follows:
```C++
pid.set_target(motion.pos);
ff.calculate(motion.vel, motion.accel);
```
and the output is generated with this:
```C++
output = PID_out + FeedForward_out;
```

#### Object Creation
```C++
double max_vel = 5, accel = 2;
pid_config_t my_pid_cfg = {
    .p = .2,
    .i = .03,
    .d = .08
};
ff_config_t my_ff_cfg = {
    .kS = 0.01,
    .kV = 0.2,
    .kA = 0.04
};
MotionController my_motion(max_vel, accel, my_pid_cfg, my_ff_cfg);
```

#### Usage

Subsystems that use motion profiles will generally accept them as parameters (such as `drive_to_point()`). Avoid sharing motion profiles between subsystems and *never* use the same profile twice at the same time. For tuning instructions, see [Robot Tuning - Motion Profiles](https://github.com/RIT-VEX-U/Core/wiki/4-%7C-Robot-Tuning#motion-profile)

_<u>Method Headers</u>_
```C++
void MotionController::init(double start_pt, double end_pt);
double MotionController::update(double sensor_val);
bool MotionController::is_on_target();
```
_<u>Usage Example</u>_
```C++
// Driving subsystem example
while( drive_system.drive_forward(12, my_motion, directionType::fwd) == false ) { vexDelay(50); }

// Custom use - sensor + motor
my_motion.init( my_sensor.get(), 50 );
do
{
    double out = my_motion.update( my_sensor.get() );
    motor.spin(out);
    vexDelay(50);
} while ( my_motion.is_on_target() == false );
```

# Pure Pursuit

# Generic Auto

# Auto Chooser