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
_[Note - this class is still under development and is subject to change.]_  
[Header](https://github.com/RIT-VEX-U/Core/blob/master/include/utils/pure_pursuit.h) | [Source](https://github.com/RIT-VEX-U/Core/blob/master/src/utils/pure_pursuit.cpp)

Pure Pursuit is a method of autonomous robot driving, that allows the robot to autonomously drive through a set of waypoints without stopping and turning.  
![image](https://user-images.githubusercontent.com/12285261/190701261-e064c3a7-db6f-43ca-95b9-380d1a95a87c.png)  
This is accomplished by taking a list of points (x,y), connecting them, and then choosing a "lookahead point" along the lines that the robot will attempt to follow. This will inherently cause the robot to smooth out the point map, and follow without sudden changes in direction.

The pure pursuit class also has the ability to generate what's called a Hermite curve. A list of "Hermite points" (which includes x, y, direction and magnitude each) is used to generate a curve the robot can follow. This is best paired with visualization software, since it's difficult to guess the direction and magnitude.

So far pure pursuit has only been implemented in the TankDrive class. We are planning to make it more object-oriented friendly in the future.

#### Usage

_<u>Function Headers</u>_
```C++
// core/include/utils/pure_pursuit.h
std::vector<Vector::point_t> line_circle_intersections(Vector::point_t center, double r, Vector::point_t point1, Vector::point_t point2);
Vector::point_t get_lookahead(std::vector<Vector::point_t> path, Vector::point_t robot_loc, double radius);
std::vector<Vector::point_t> inject_path(std::vector<Vector::point_t> path, double spacing);
std::vector<Vector::point_t> smooth_path(std::vector<Vector::point_t> path, double weight_data, double weight_smooth, double tolerance);
std::vector<Vector::point_t> smooth_path_cubic(std::vector<Vector::point_t> path, double res);
std::vector<Vector::point_t> smooth_path_hermite(std::vector<hermite_point> path, double step);
```
_<u>Usage Example</u>_  
See [Subsystems | Tank Drive - Autonomous](https://github.com/RIT-VEX-U/Core/wiki/2-%7C-Subsystems#autonomous)


# CommandController

A way of decoratively constructing an auto path. 

The two most important functions are:
- The constructor `CommandController(initializer_list<AutoCommand *> l)`
- The run function which starts the robot running.

## Simplest Example

```c++
    CommandController cc{
        drive_sys.TurnDegreesCmd(90),
        drive_sys.DriveForwardCmd(10, vex::reverse),
    };

    cc.run();
```

This will construct a path that turns 90 degrees then drives forward 10 inches.

## Parallel
Sometimes you need to do multiple things at once. To control this there is an AutoCommand called Parallel. All commands specified will be run at the same time. Only after all commands have finished or timed out will control move on from parallel

```c++

    CommandController cc{

        new Parallel{
            new DriveForwardCommand(drive_sys, drive_fast_feedback, 10, vex::forward),
            new InakeUpCommand(intake_solenoid),
        },
        new DriveForwardCommand(drive_sys, drive_fast_feedback, 10, vex::forward),


    };

    cc.run();

```

## InOrder

In some cases you will need to do multiple things in order in a Parallel or Branch command. For that there is the InOrder command. It will run its sub commands in the order specified. 

```c++
    CommandController cc{

        new Parallel{
            new DriveForwardCommand(drive_sys, drive_fast_feedback, 10, vex::forward),
            new InOrder{
                new DelayCommand()
                new InakeUpCommand(intake_solenoid),
            }
        },
        new DriveForwardCommand(drive_sys, drive_fast_feedback, 10, vex::forward),


    };

    cc.run();
    

```


## Branch

```c++
    CommandController cc{
        new DoSomething(),
        new Branch{
            IfTimePassed(10),
            new DriveForwardCommand(drive_sts, drive_fast_feedback, 10, vex::forward),
            new DriveForwardCommand(drive_sts, drive_fast_feedback, -10, vex::forward),
        },
        new DoSomethingElse(),

    };

    cc.run();
```
This will do something, then when it hits branch, if 10 seconds have passed since the beginning of auto, the drive forward 10 inches will run and if not, the drive backward 10 inches will run. After whichever has run has run, the flow joins back and the program continues.


### Condition
The Branch command takes a Condition as its first argument. A condition is a predicate (function returning a bool) that is executed at runtime. 
```c++
class Condition
{
public:
  virtual bool test() = 0;
};
```
Override this class to create your own conditions to control branching in your code.

# Generic Auto

***Deprecated! Use CommandController instead***

[Header](https://github.com/RIT-VEX-U/Core/blob/master/include/utils/generic_auto.h) | [Source](https://github.com/RIT-VEX-U/Core/blob/master/src/utils/generic_auto.cpp)

Autonomous programs at RIT are generally programmed via state machines, which in the past were set up manually for every program ([See example - if you dare](https://github.com/RIT-VEX-U/2019-2020-BIG/blob/master/src/autonomous.cpp#L109)). GenericAuto aimed to fix this by making state definitions easier, with a single `add()` method. Once the states are defined, a single `run()` method will run through all the states, start to end.

#### Object Creation
```C++
GenericAuto my_auto;
```
#### Usage
GenericAuto acts like a queue of states. The `add()` methods will tack another state onto the end of queue, and `run()` will execute each state, first-in-first-out. Each `add()` method inputs a function pointer that has 0 parameters and returns a boolean. The return value is a signal that the state has completed and is ready to move on to the next state (when `true`).

_<u>State Definition</u>_ (`add()`, `add_async()`, `add_delay()`) - The normal `add()` method will add a state that will block execution of the next state until it has returned true. `add_async()` will add a state that runs in a background task and immediately execute the next state. `add_delay()` simply waits until a certain amount of time has passed before moving on to the next state.

_<u>Auto Execution</u>_ (`run()`) - After all the states have been added, `run()` must be called to actually run the autonomous program. The method accepts a boolean `blocking`, which when `true`, will halt the program until all the states have been executed. When `false`, `run()` will run the current state in the list and return, and expects the programmer to call `run()` again in a loop until it returns `true` (indicating it's finished)

_<u>Method Headers</u>_
```C++
typedef std::function<bool(void)> state_ptr;
void add(state_ptr);
void add_async(state_ptr);
void add_delay(int ms);
bool run(bool blocking);
```
_<u>Usage Example</u>_
```C++
// Lambda return function pointers and have the form "[capture group](parameters){executed code}"
my_auto.add( [](){ return drive_system.drive_to_point(12, 24, 0.8, 1, directionType::fwd); } );
my_auto.add_async( [](){ return lift.set_position(UP); } );
my_auto.add_delay( 1000 );
my_auto.add( [](){ return drive_system.turn_to_heading(90, 1.0); } );
my_auto.run(true);
```

# Auto Chooser
[Header](https://github.com/RIT-VEX-U/Core/blob/master/include/utils/auto_chooser.h) | [Source](https://github.com/RIT-VEX-U/Core/blob/master/src/utils/auto_chooser.cpp)

During a season, we usually code between 4 and 6 autonomous programs. Most teams will change their entire robot program as a way of choosing autonomi, but this may cause issues if you have an emergency patch to upload during a competition. This class was built as a way of using the robot screen to list autonomous programs, and the touchscreen to select them.

![PXL_20220320_183232246](https://user-images.githubusercontent.com/12285261/190712136-92be7a95-1a38-4a43-8736-2555994b5ba4.jpg)

#### Object Creation
```C++
AutoChooser my_autochooser(Brain);
```

#### Usage

There are two steps to set up the autonomous chooser: adding the options, and getting the chosen option. After items are added, they will appear on the Brain's screen in orange. Selecting an option will turn it white.

Note - Input the options in `src/robot-config.cpp:vexCodeInit()` - this is run when the robot starts up and before autonomous is run. Check for the chosen option right before autonomous is run.

_<u>Method Headers</u>_
```C++
void add(std::string name);
std::string get_choice();
```
_<u>Usage Example</u>_
```C++
// Setup
my_autochooser.add("Do Thing 1");
my_autochooser.add("Do Thing 2");

// Getting Input
std::string choice = my_autochooser.get_choice();
if( choice == "Do Thing 1")
    thing_1_auto.run(true);
else if( choice == "Do Thing 2")
    thing_2_auto.run(true);
```

# Moving Average
A moving average  (sometimes called a windowed average) is a way of smoothing out noisy sensor data. Assuming the noise is evenly distributed above and below the actual value, the average will converge to the actual value. 

#### Object Creation
```C++
MovingAverage myMovingAverage(10);          // Create with window size of 10
MovingAverage myMovingAverage(10, 2.0);     // Create with window size of 5 and starting value of 2.0
```
#### Usage
There are two parts to using a MovingAverage: feeding in measurements and reading the smoothed value. 
1. As the main loop runs, add measurements to the moving average using ```add_entry(value)```. 
2. When you need to use the value, call ```get_average()``` to calculate the average in the window specified. (note: if the size of the window is large, try to avoid repeatedly calling get_average in a single iteration because it loops through all the data to calculate the smoothed value)

_<u>Method Headers</u>_
```C++
void MovingAverage::add_entry(double n);
double MovingAverage::get_average();
```


# Exponential Moving Average
An exponential moving average  (sometimes called a windowed average) is a way of smoothing out noisy sensor data. Assuming the noise is evenly distributed above and below the actual value, the average will converge to the actual value. It differs from a simple moving average in that it weights recent readings more heavily than old readings meaning the output lags less but is more susceptible to noise.

#### Object Creation
```C++
ExponentialMovingAverage myMovingAverage(10);          // Create with window size of 10
ExponentialMovingAverage myMovingAverage(10, 2.0);     // Create with window size of 5 and starting value of 2.0
```
#### Usage
There are two parts to using a ExponentialMovingAverage: feeding in measurements and reading the smoothed value. 
1. As the main loop runs, add measurements to the moving average using ```add_entry(value)```. 
2. When you need to use the value, call ```get_average()``` to calculate the average in the window specified. (note: if the size of the window is large, try to avoid repeatedly calling get_average in a single iteration because it loops through all the data to calculate the smoothed value)

_<u>Method Headers</u>_
```C++
void ExponentialMovingAverage::add_entry(double n);
double ExponentialMovingAverage::get_average();
```

## Comparison of Simple and Exponential

![image](https://github.com/RIT-VEX-U/Core/assets/44383226/0f4d8fea-76bc-4826-9478-e2747f1bc7e3)

