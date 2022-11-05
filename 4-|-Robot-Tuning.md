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
### 1. Finding suitable `max_v` and `accel` values.
- The `max_v` or maximum velocity that the robot can drive. If the robot is left to drive at 100% forward, after it has stopped speeding up that is the maximum velocity.
- The `accel` or acceleration is the the rate at which the robot can accelerate using 100% power. 
The `max_v` and `accel` determine the shape of the S curve. This [graph](https://www.desmos.com/calculator/rkm3ivu1yk) shows how each of these determine the shape. 

If these values are not correct, then the the motion profile will tell the robot to do things it is unable to do. Because a motion profile is a feedforward control scheme, it has no idea where the robot is and gives commands based on time. If the model predicts that the robot is at the target position it will stop telling the robot to move even if the robot is nowhere near the target. 

To find `max_v` and `accel` running a function like the following:
```C++
void test_speed(){
    double accel_time = 1.25;   //Drive forward at 100% for this many seconds.
    double decell_time = 0.25;  //Drive at 0% for this many seconds to measure how we decelerate. 
    double time = 0;
    double dt = 0.02;

    MovingAverage *pos_avg = new MovingAverage(2);
    double displacement= 0;
    double last_displacement= 0;

    MovingAverage *vel_avg = new MovingAverage(5);
    double velocity = 0;
    double last_velocity = 0;

    MovingAverage *acc_avg = new MovingAverage(5);
    double acceleration = 0;

    position_t start_position = odom.get_position();
    position_t position = odom.get_position();
    
    while (time<accel_time + decell_time && main_controller.ButtonA.pressing()){

        if (time<accel_time){
            drive_sys.drive_tank(1, 1);
        } else {
            drive_sys.drive_tank(-0.1, -0.1);
        }
        position = odom.get_position();
        
        
        displacement = OdometryBase::pos_diff(start_position, position);
        pos_avg->add_entry(displacement);
        displacement = pos_avg->get_average();
        
        velocity = (displacement - last_displacement)/dt;
        vel_avg->add_entry(velocity);

        velocity = vel_avg->get_average();

        acceleration = (velocity - last_velocity)/dt;
        acc_avg->add_entry(acceleration);
        acceleration = acc_avg->get_average();


        printf("%f\t%f\t%f\t%f\n", time, displacement, velocity, acceleration);
        fflush(stdout);

        time += dt;
        vexDelay((int)(dt*1000));
        last_displacement = displacement;
        last_velocity = velocity;
    }
}
```
Then you can use [this](https://docs.google.com/spreadsheets/d/1PgGmWS5uAXeRC-iBJ7UJuEpn1YazkcZbFPo2ovTjkCo/edit?usp=sharing) fun spreadsheet. Instructions for use there will tell you how to get `accel` and `max_vel`.

### 2. Run the tune_feedforward()
Take kS, kV and, kA printed out and add them to drive motion profile. 

# Autonomous Turning
## PID Only
## Motion Profile

# Lift

# Flywheel