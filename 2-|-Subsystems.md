# Robot Config Prerequisite
[Header](https://github.com/RIT-VEX-U/Core/blob/master/include/robot_specs.h)

The drivetrain and odometry classes need a set of configurations in order to function. This struct holds all the tunings required for these subsystems, and allows them to be passed around easily in one package. This also allows for one central location where the programmer can do all drive-related tuning.

#### Configuration Example
```C++
// src/robot-config.cpp
robot_specs_t robot_config = {
  .robot_radius = 12, // inches
  .odom_wheel_diam = 2.84, // inches
  .odom_gear_ratio = 1.03, // inches
  .dist_between_wheels = 9.18, // inches
  .drive_correction_cutoff = 12, //inches
  .drive_pid = (PID::pid_config_t) 
  {
    .p = .1,
    .i = .001,
    .d = .008,
    .f = 0,
    .k = .05,
    .deadband = 0.3,
    .on_target_time = 0
  },
  .turn_pid = (PID::pid_config_t)
  {
    .p = 0.025,
    .i = 0.01,
    .d = 0.0015,
    .f = 0,
    .deadband = 5,
    .on_target_time = 0.1
  },
  .correction_pid = (PID::pid_config_t)
  {
    .p = .01,
  }
};
```

# Tank Drive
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

In order to use any of these, TankDrive requires a tuned Odometry object when initialized, and tuned feedback controllers. See [Odometry](https://github.com/RIT-VEX-U/Core/wiki/2-%7C-Subsystems#odometry) below and [Robot Tuning](https://github.com/RIT-VEX-U/Core/wiki/4-%7C-Robot-Tuning#odometry) for instructions how to set these up.

<u>_Relative Motion_</u> (`drive_forward()` and `turn_degrees()`) - The robot will drive X inches forward, relative to it's current position, or turn X degrees relative to it's current rotation. Relative position functions are easier to program and understand, but can be inaccurate over time due to error buildup over multiple maneuvers.

<u>_Absolute Motion_</u> (`drive_to_point()`, `turn_to_heading()` and `pure_pursuit()`) - The robot will drive to a specified point on the field (x,y), or turn to an absolute heading relative to the field (90 degrees forwards, positive counter-clockwise). This requires extra tuning, but will be much more accurate over multiple maneuvers. Pure pursuit allows for smooth turning and can save time over a stop-turn-continue approach, but is difficult to tune without a GUI path visualizer.

<u>_Method Signatures_</u>
```C++
// Manual feedback entry (to control speed)
bool drive_forward(double inches, directionType dir, Feedback &feedback, double max_speed=1);
bool turn_degrees(double degrees, Feedback &feedback, double max_speed=1);
bool drive_to_point(double x, double y, vex::directionType dir, Feedback &feedback, double max_speed=1);
bool turn_to_heading(double heading_deg, Feedback &feedback, double max_speed=1);
bool pure_pursuit(std::vector<point_t> path, directionType dir, double radius, Feedback &feedback, double max_speed=1);

// Default feedback (in robot_specs_t)
bool drive_forward(double inches, directionType dir, double max_speed=1);
bool turn_degrees(double degrees, double max_speed=1);
bool drive_to_point(double x, double y, vex::directionType dir, double max_speed=1);
bool turn_to_heading(double heading_deg, double max_speed=1);
bool pure_pursuit(std::vector<point_t> path, directionType dir, double radius, double max_speed=1);
```

All of the functions run asynchronously, meaning when called it will immediately exit with a status of whether or not the movement has completed. These autonomous functions are generally run through a manager, such as the [ACS (Auto Command Structure) system](https://github.com/RIT-VEX-U/Core/wiki/3-%7C-Utilites#commandcontroller). For testing purposes, you can call them in a loop.

<u>_Usage Examples_</u>
```C++
// (delay required for PID loop to function)
while ( drive_system.drive_forward(12, 0.8, 1.0, directionType::fwd) == false ) { vexDelay(50); }
while ( drive_system.turn_to_heading(180, 1.0) == false ) { vexDelay(50); }
while ( drive_system.drive_to_point(12, 12, 0.8, 1.0, directionType::fwd) == false ) { vexDelay(50); }
while ( drive_system.turn_to_heading(180, 1.0) == false ) { vexDelay(50); }

// OR

std::vector<point_t> path1 = {
   {.x=0, .y=0},
   {.x=0, .y=24},
   {.x=24, .y=24}
};

// Add each "command" to the queue
CommandController auto1;
auto1.add({
    new DriveForwardCommand(drive_sys, drive_pid, 12, directionType::fwd, .4),
    new TurnDegreesCommand(drive_sys, turn_pid, 90, .5),
    new DriveToPointCommand(drive_sys, drive_mprofile, 24, 24, directionType::rev),
    new TurnToHeadingCommand(drive_sys, turn_mprofile, 270),
    new PurePursuitCommand(drive_sys, drive_mprofile, path1, directionType::fwd, 12)
});

// Run each command in order
auto1.run();
```

# Mecanum Drive
[Header](https://github.com/RIT-VEX-U/Core/blob/master/include/subsystems/mecanum_drive.h) | [Source](https://github.com/RIT-VEX-U/Core/blob/master/src/subsystems/mecanum_drive.cpp)

Mecanum is a holonomic drivetrain, meaning it allows the robot to drive and turn like a tank, but also strafe left or right depending on the rotation of each individual wheel. The mecanum wheel has rollers angled at 45 degrees, so using this drivetrain increases maneuverability at the cost of traction.

_This section is paused until MecanumDrive can be brought up to date._

# Odometry
Base ([Header](https://github.com/RIT-VEX-U/Core/blob/master/include/subsystems/odometry/odometry_base.h) | [Source](https://github.com/RIT-VEX-U/Core/blob/master/src/subsystems/odometry/odometry_base.cpp))  
OdometryTank ([Header](https://github.com/RIT-VEX-U/Core/blob/master/include/subsystems/odometry/odometry_tank.h) | [Source](https://github.com/RIT-VEX-U/Core/blob/master/src/subsystems/odometry/odometry_tank.cpp))

Odometry is the system of finding a robot's location in space by tracking where it's been in the past using sensors. As of now, all the odometry modules use encoders on the drive wheels and an optional (but recommended) IMU for this.

The OdometryTank object can use two different methods of gathering drive data: either by using encoders built-in to the drive motors, or using something called "dead wheels", where two non-driven wheels are free to spin with encoders attached. The dead wheel approach is preferable, since it is less susceptible to error due to slippage.

#### Object Creation
```C++
OdometryTank odometry(left_motor_group, right_motor_group, robot_config, &imu);
// OR
OdometryTank odometry(left_encoder, right_encoder, robot_config, &imu);
```

#### Usage

Odometry is a "start and forget" subsystem, which means once it's created and configured, it will constantly run in the background and track the robot's X, Y and rotation coordinates.

See [Robot Tuning](https://github.com/RIT-VEX-U/Core/wiki/4-%7C-Robot-Tuning#odometry) for setup and tuning instructions.

<u>_Position Control_</u> (`get_position()`, `set_position()` and `get_speed()`) - Get the robot's position on the field in X (right=positive), Y (forward=positive), and rotation (forward=90 degrees, counterclockwise is positive). You can set the current position to the default (x=0, y=0, rot=90) with empty parameters, or input a custom position for autonomous programs. The get_speed() function returns the speed of the robot, comparing to the last update.

<u>_Task Control_</u> (`update()` and `end_async()`) - Controls the synchronous aspect of the subsystem. If the subsystem was started without a background task (by appending "false" to the constructor parameters), or if `end_async()` was called, the background task will exit and `update()` must be called periodically for the robot to continue tracking it's position.

<u>_Mathematical Functions_</u> (`pos_diff()`, `rot_diff()` and `smallest_angle()`) - These are static functions, and thus must be called `OdometryBase::function_name()`. With them you can easily get the position difference between two points (always positive), the rotation difference between two positions (positive if pos2 > pos1), and the smallest difference between two angles (always between -180 and +180).

<u>_Method Signatures_</u>
```C++
// Position Control
position_t get_position(void);
void set_position(const position_t &newpos=zero_pos);
double get_speed();

// Task Control
position_t update();
void end_async();

// Mathematical Functions
static double pos_diff(position_t pos1, position_t pos2);
static double rot_diff(position_t &pos1, position_t &pos2);
static double smallest_angle(double start_deg, double end_deg);
```

<u>_Usage Examples_</u>
```C++
position_t pos1 = {.x=0, .y=0, .rot=90};
position_t pos2 = odometry.get_position();
odometry.set_position( {.x=12, .y=24, .rot=0} );

double distance = OdometryBase::pos_diff(pos1, pos2);
double rotation = OdometryBase::rot_diff(pos1, pos2);
double angle = OdometryBase::smallest_angle(pos1.rot, rotation);
```

# Lift
[Header](https://github.com/RIT-VEX-U/Core/blob/master/include/subsystems/lift.h)

The Lift class generalizes the control of various different types of lifts (4bar + variants, linear) for both autonomous and operator control. The lift and its feedback loops operate asynchronously, and depending on what mode it's in, will fight gravity and change in position.

This class is a template, and must be created in reference to a map of set position labels and encoder values. For information on tuning, see [Robot Tuning](https://github.com/RIT-VEX-U/Core/wiki/4-%7C-Robot-Tuning#lift).

#### Object Creation
```C++
// HEADER
enum LiftPosition {DOWN, LOW, DRIVING, UP};
extern std::map<LiftPosition, double> lift_map;
extern Lift<LiftPosition> lift_system;

// SOURCE
map<LiftPosition, double> lift_map {
  {DOWN, 0},
  {LOW, 0.4},
  {DRIVING, 0.6},
  {UP, 1.9}
};

Lift<LiftPosition> lift_system(lift_motors, lift_cfg, lift_map);
```
#### Initialization

There are a few handy initialization methods for Lift. This includes `set_sensor_function()`, `set_sensor_reset()`, and `home()`.

`set_sensor_function()` - Allows the lift to use a custom sensor for its position. It accepts a function pointer, and is designed to be compatible with potentiometers and encoders - but any function that returns a double can be used.

`set_sensor_reset()` - A custom hook for resetting a custom sensor. During homing, this will be called to externally reset the custom sensor defined in set_sensor_function.

`home()` - This function will slowly bring the lift down to it's zero position until either the (optional) limit switch has been pressed, or the lift motors draw a certain amount of current. After which the lift is "homed" and the sensor value is reset to 0. This function _is blocking_, but can be run inside a task as long as no other lift-related functions are called.

_<u>Method Signatures</u>_
```C++
void set_sensor_function(double (*fn_ptr) (void));
void set_sensor_reset(void (*fn_ptr) (void));
void home();
```
_<u>Usage Example</u>_
```C++
// During init
lift_system.set_sensor_function([](){  return my_encoder.rotation(rotationUnits::rev); });
lift_system.set_sensor_reset(my_encoder.resetRotation);
lift_system.home();
```

#### Opcontrol

Directly control the movement of the lift with the remote. 

`control_continuous()` - Holding the 'up' button will move the lift up at a specified speed, and 'down' will do the same (with dampening because of gravity), and when let go, the lift will hold its last position.

`control_manual()` - Does the same, but has no holding force when the buttons are let go.

`control_setpoints()` - Allows the driver to cycle through the set positions with the up and down buttons.

_<u>Method Signatures</u>_
```C++
void control_continuous(bool up_ctrl, bool down_ctrl);
void control_manual(bool up_btn, bool down_btn, int volt_up, int volt_down);
void control_setpoints(bool up_step, bool down_step, vector<T> pos_list);
```
_<u>Usage Example</u>_
```C++
bool up_btn = controller.ButtonUp.pressing(), down_btn = controller.ButtonDown.pressing();

lift_system.control_continuous(up_btn, down_btn);
// OR
lift_system.control_manual(up_btn, down_btn, 12, 3);
// OR
static std::vector<LiftPosition> positions = {DOWN, LOW, UP};
lift_system.control_setpoints(up_btn, down_btn, positions);
```

#### Autonomous

Autonomously move the lift to set positions. All movement functions are non-blocking, and return true when the movement has finished.

`set_position()` - Move the lift to one of the setpoints predefined in the setpoint map

`set_setpoint()` - Move the lift to an arbitrary sensor value

_<u>Method Signatures</u>_
```C++
bool set_position(T pos);
bool set_setpoint(double val);
```
_<u>Usage Example</u>_
```C++
// During autonomous
GenericAuto a1;
a1.add([](){ return lift_system.set_position(UP); }); // defined in LiftPosition
a1.add([](){ return lift_system.set_setpoint(0.2); }); // in encoder units
a1.run();
```

#### Task Control

The Lift PID runs in the background. Whenever an Opcontrol movement takes place, the PID is temporarily disabled by the program and restarted when the lift needs to hold its position, or an autonomous function is called. This can be manipulated outside the class if needed.

`get_async()` - Gets whether or not the background PID is enabled

`set_async()` - Temporarily disable or enable the background holding PID

`hold()` - The PID function call itself. This is run periodically in the background task and is required to run the control loop.

_<u>Method Signatures</u>_
```C++
bool get_async();
void set_async(bool val);
void hold();
```
_<u>Usage Example</u>_
```C++
// Switching from automatic holding to manual holding
if( lift_system.get_async() == true )
    lift_system.set_async(false);

while(true)
{
    lift_system.hold();
    vexDelay(50);
}
```

# Custom Encoders

[Header](https://github.com/RIT-VEX-U/Core/blob/master/include/subsystems/custom_encoder.h) | [Source](https://github.com/RIT-VEX-U/Core/blob/master/src/subsystems/custom_encoder.cpp)

Many times VEXU teams will swap out the default VEX encoders for custom, higher resolution encoders. Because of the resolution change, a compatibility layer was needed, and so we created CustomEncoder as a wrapper class around vex::encoder.

#### Object Creation
```C++
// Creates an encoder on Ports A and B, with 2048 ticks per revolution.
CustomEncoder my_encoder(Brain.ThreeWirePort.A, 2048);
```

#### Usage

Follow [the VEX API documentation](https://api.vexcode.cloud/v5/class/classvex_1_1encoder?member=classvex_1_1encoder_1a7e8d0270e36e40e21969f89287a04640), as all the methods are the same.

# Flywheel
[Header](https://github.com/RIT-VEX-U/Core/blob/master/include/subsystems/flywheel.h) | [Source](https://github.com/RIT-VEX-U/Core/blob/master/src/subsystems/flywheel.cpp)

#### Object Creation
There are 4 ways to create a flywheel object, each corresponding to a different control scheme.
``` C++
vex::motor_group motors = ...;
FeedbackController controller = ...;
Feedforward::ff_config_t helper = {.kV = 0.01};
MovingAverage filter = ...;

// Creates a Flywheel with an 18 : 1 gear ratio from motor output to flywheel speed
Flywheel fw(motors, controller helper, 18.0, filt);

```
There are two main modes of control for a flywheel - RPM control and Raw control. RPM Control uses the control method specified when creating a Flywheel object to reach and stay at a set point. 
```C++
spin_rpm(desired_rpm);
```
Manual control spins the motor at -100% to 100% (-1 to 1). This works by setting the output voltage of the motor.
```C++
spin_manual(double speed, directionType dir=fwd);
```
Other helpful functions include
```C++
double get_target //returns the RPM that the flywheel is trying to achieve.
double getRPM();        //returns the measured RPM of the flywheel
void stop();           //stops the motors and the background tasks that try to get them to achieve a set speed
bool is_on_target();   // returns true if the flywheel is on target according to the feedback controller
screen::Page *Page()   // return an informational page displaying stats about the flywheel system for the Screen subsystem
```
![flywheel_page](https://github.com/RIT-VEX-U/Core/assets/44383226/5f69c2a9-55da-4db3-b2f4-2f616ad311ed)




# Screen
[Header](https://github.com/RIT-VEX-U/Core/blob/master/include/subsystems/screen.h) | [Source](https://github.com/RIT-VEX-U/Core/blob/master/src/subsystems/screen.cpp)
The Screen system (`screen.h`) allows for a slideshow like way of showing information on the brain screen.

to start a screen task: 
```c++
std::vector<screen::Page *> pages = {...}

screen::start_screen(Brain.Screen, pages);
```

## Builtin Widgets

These button and slider are included for your page development needs

### Slider
Updates a double based off of a slider on screen

```c++
// at creation
double val = 0;
Slider slider =  Slider(val, 0.0, 0.5, Rect{{60, 20}, {210, 60}}, "Val"),

// in the update() function of the page
if (slider.update(was_pressed, x, y)){
    printf("updated\n");
]

// in the draw() function of the page
slider.draw(scr, first_draw, frame_number);

```
![sliders](https://github.com/RIT-VEX-U/Core/assets/44383226/ed473ba3-6330-43e2-91d3-4f8c889d2bd9)



## Builtin Pages
The `screen.h` file has some builtin screens that are used in pretty much every competition.

### OdometryPage

The Odometry Page presents the robots state estimation alongside a pretty map of the field.
The field map must be loaded on the SD card at `vex_field_240p.png`. If it is not, only a textual representation of the pose will be shown
Additionally, the constructor takes a width and height parameter that defines the bounding box of the robot. This will be used in the visualization. 

```c++
OdometryTank odom{left_motors, right_motors, robot_cfg};
pages = {new screen::OdometryPage(odom, 12, 12, true)};

```

![odom](https://github.com/RIT-VEX-U/Core/assets/44383226/887c5a87-334b-4bff-b3cc-f60a509c525d)



### StatsPage

The Stats page presents information about motors and the battery.
It shows the temperature, port, name and plugged-in-ness of motors and the temperature, percentage and voltage of the battery.
To create a StatsPage, you  first need a `std::map` of names and motors, then construct the page with that map.  


```c++
std::map<std::string, vex::motor &> motor_names = {
    {"left f", left_front},
    {"left b", left_middle},

    {"right f", right_front},
    {"right b", right_back},
};
pages = {new screen::StatsPage(motor_names)};
```
![motor_screen](https://github.com/RIT-VEX-U/Core/assets/44383226/f45686f1-fb3f-4a4a-9d66-3d695bf9c503)


### Autochooser

[Header](https://github.com/RIT-VEX-U/Core/blob/master/include/utils/auto_chooser.h) | [Source](https://github.com/RIT-VEX-U/Core/blob/master/src/utils/auto_chooser.cpp)

During a season, we usually code between 4 and 6 autonomous programs. Most teams will change their entire robot program as a way of choosing autonomi, but this may cause issues if you have an emergency patch to upload during a competition. This class was built as a way of using the robot screen to list autonomous programs, and the touchscreen to select them.


```c++
chooser = new AutoChooser({"Auto 1", "Auto 2", "Auto 3", "Auto 4"}

pages = {chooser),
screen.run(Brain.Screen, pages);
```

Then, at the start of `autonomous` you can call 
`chooser->get_choice()` which will return an index to the selected one. By default, the first choice is selected


![auto_screen](https://github.com/RIT-VEX-U/Core/assets/44383226/625cff54-6c10-4a46-9031-e93ced793d41)

### Pid Tuning Page

A page that allows the tuning of an arbitrary pid controller

```c++
PID pid_con = new PID(...);
pages = {new PIDPage(pid_con, "My Pid")};
```
then when tuning simply use your PID control as usual. Whenever you make an adjustment on the screen, the PID controller will automatically update. 

![pid](https://github.com/RIT-VEX-U/Core/assets/44383226/3ba489ba-a85e-46f7-b193-820cbf33b0f1)

