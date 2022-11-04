# Odometry
Tuning Variables:
- Encoder PPR (points per rotation)
- Encoder wheel diameter
- Tracking Wheelbase
- Horizontal Tracking Wheelbase [WIP]
- Robot Radius

#### Encoder PPR
The points per rotation is dependent on what encoders we use. Default VEX encoders are 90 PPR, and the custom encoders our Hardware team uses currently are 2048 PPR. You can double check this by setting the PPR to 1, rotating the wheel 1 revolution, and dividing the measured value by 4 (due to quadrature encoding)

#### Encoder Wheel Diameter
This variable determines how far the robot travels per one rotation of the wheel.  
1. Set the initial diameter to `1` in the `robot_specs_t` struct
2. Place the robot on the field and run a tape measure alongside the robot
3. Reset odometry, then push the robot a certain distance (further is better) by hand while printing odometry's Y position to the terminal
4. Calculate the wheel diameter with `diameter = distance / y_pos`

#### Robot Wheelbase
The wheelbase is how the robot translates encoder data into a robot rotation relative to the field. It is the distance between the left and right tracking wheel, and uses arclength to calculate heading.  
1. Set initial wheel base to `1000` in the `robot_spects_t` struct
2. Place the robot on the field, parallel to a seam in the tile as a starting reference
3. Reset odometry's rotation to 0, and spin the robot counterclockwise 10 times slowly (via the motors to preserve center of rotation), avoiding all linear movement while printing odometry's rotation. Near the end, do final adjustments by hand.
4. Calculate the wheelbase with `wheelbase = measured_rot * 10 / 36`

#### Robot Radius
This defines a radius around the robot, and is useful in drive functions that require correction cutoff, such as drive_to_point. (When a point is within this radius, the robot will stop correcting towards it)

Measure the distance from one corner of the robot to the other. Half of this is the robot radius.

# Autonomous Driving
## PID Only
## Motion Profile
1. Finding suitable `max_v` and `accel` values.
The `max_v` or maximum velocity that the robot can drive. If the robot is left to drive at 100% forward, after it has stopped speeding up that is the maximum velocity.
The `accel` or acceleration is the the rate at which the robot can accelerate using 100% power. 



# Autonomous Turning
## PID Only
## Motion Profile

# Lift

# Flywheel