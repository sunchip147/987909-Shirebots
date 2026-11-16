# ---------------------------------------------------------------------------- #
#                                                                              #
# 	Module:       main.py                                                      #
# 	Author:       Sunch                                                        #
# 	Created:      9/27/2025, 11:32:50 AM                                       #
# 	Description:  V5 project                                                   #
#                                                                              #
# ---------------------------------------------------------------------------- #

# --- VEX V5 API ---
# The vex module should be automatically available in a VEXcode V5 Python project.
from vex import *
import math
import random
import time

# --- Robot Setup ---
brain = Brain()
controller = Controller(PRIMARY)

# Drivetrain Motors
left_motor = Motor(Ports.PORT1, GearSetting.RATIO_6_1, True) #1
left_motor_2 = Motor(Ports.PORT6, GearSetting.RATIO_6_1, True) #6
left_motor_3 = Motor(Ports.PORT20, GearSetting.RATIO_6_1, True) #20
right_motor = Motor(Ports.PORT11, GearSetting.RATIO_6_1, False) #11
right_motor_2 = Motor(Ports.PORT15, GearSetting.RATIO_6_1, False)
right_motor_3 = Motor(Ports.PORT12, GearSetting.RATIO_6_1, False) #12

#Intake/scoring motors 
lift = Motor(Ports.PORT13, GearSetting.RATIO_6_1, True) #13
claw_wrist = Motor(Ports.PORT14, GearSetting.RATIO_6_1, True) #4
intake = Motor(Ports.PORT3, GearSetting.RATIO_6_1, False) #3
claw_motor = Motor(Ports.PORT4, GearSetting.RATIO_6_1, False)
#claw piston
claw_piston = DigitalOut(brain.three_wire_port.h)

# Odometry Sensors
inertial_sensor = Inertial(Ports.PORT21)
forward_tracker = Rotation(Ports.PORT5, False)
sideways_tracker = Rotation(Ports.PORT17, False) #REMOVE THIS 

# --- Constants ---
PI = 3.14159265359

"""## Helper Functions"""

# --- Helper Functions ---
def reduce_angle_0_to_360(angle_degrees):
    """ Corrects an angle to be within the 0 to 360-degree range. """
    while not (0 <= angle_degrees < 360):
        if angle_degrees < 0:
            angle_degrees += 360
        elif angle_degrees >= 360:
            angle_degrees -= 360
    return angle_degrees

def reduce_angle_negative_180_to_180(angle_degrees):
    """ Corrects an angle to be within the -180 to 180-degree range. """
    while not (-180 <= angle_degrees < 180):
        if angle_degrees < -180:
            angle_degrees += 360
        elif angle_degrees >= 180:
            angle_degrees -= 360
    return angle_degrees

def reduce_angle_negative_90_to_90(angle_degrees):
    """ Corrects an angle to be within the -90 to 90-degree range. """
    while not (-90 <= angle_degrees < 90):
        if angle_degrees < -90:
            angle_degrees += 180
        elif angle_degrees >= 90:
            angle_degrees -= 180
    return angle_degrees

def cubic(input_val):
    """ A cubic function for smoother joystick control. """
    if input_val != 0:
        return (input_val ** 3) / (100 * abs(input_val))
    return 0

def throttle(input_val):
    if input_val != 0:
        return (input_val ** 5) / (10000 * input_val * input_val)
    return 0

def convert_to_degrees(angle_radians):
    """ Converts radians to degrees. """
    return angle_radians * 180 / PI

def convert_to_radians(angle_degrees):
    """ Converts degrees to radians. """
    return angle_degrees * PI / 180

def limit_input_min_and_max(input_val, min_val, max_val):
    """ Limits an input value to a specified minimum and maximum. """
    if input_val < min_val:
        return min_val
    elif input_val > max_val:
        return max_val
    return input_val

"""# PID Control"""

# --- PID Control ---
# Drive PID Variables
accumulated_drive_error = 0
previous_drive_error = 0
drive_settle_time_passed = 0
drive_pid_runtime = 0

# Drive PID Constants
drive_kp = 2.5
drive_ki = 0
drive_kd = 7.8

def drive_pid(drive_error, custom_drive_kp=drive_kp, custom_drive_ki=drive_ki, custom_drive_kd=drive_kd, drive_integral_threshold=10, drive_settle_error=2):
    global accumulated_drive_error, previous_drive_error, drive_settle_time_passed, drive_pid_runtime

    if abs(drive_error) < drive_integral_threshold:
        accumulated_drive_error += drive_error
    if drive_error * previous_drive_error < 0:
        accumulated_drive_error = 0

    drive_output = custom_drive_kp * drive_error + custom_drive_ki * accumulated_drive_error + custom_drive_kd * (drive_error - previous_drive_error)
    previous_drive_error = drive_error

    if abs(drive_error) < drive_settle_error:
        drive_settle_time_passed += 10
    else:
        drive_settle_time_passed = 0

    drive_pid_runtime += 10
    return drive_output

# Turn PID Variables
accumulated_turn_error = 0
previous_turn_error = 0
turn_settle_time_passed = 0
turn_pid_runtime = 0

# Turn PID Constants
turn_kp = 1.2
turn_ki = 0
turn_kd = 10

def turn_pid(turn_error, custom_turn_kp=turn_kp, custom_turn_ki=turn_ki, custom_turn_kd=turn_kd, turn_integral_threshold=15, turn_settle_error=2):
    global accumulated_turn_error, previous_turn_error, turn_settle_time_passed, turn_pid_runtime

    if abs(turn_error) < turn_integral_threshold:
        accumulated_turn_error += turn_error
    if turn_error * previous_turn_error < 0:
        accumulated_turn_error = 0

    turn_output = custom_turn_kp * turn_error + custom_turn_ki * accumulated_turn_error + custom_turn_kd * (turn_error - previous_turn_error)
    previous_turn_error = turn_error

    if abs(turn_error) < turn_settle_error:
        turn_settle_time_passed += 10
    else:
        turn_settle_time_passed = 0

    turn_pid_runtime += 10
    return turn_output

#lift PID Constants
lift_kp = 7
lift_ki = 0.002
lift_kd = 12

def lift_pid(lift_error, lift_integral_threshold=10, lift_settle_error=2):
    global accumulated_lift_error, previous_lift_error, lift_settle_time_passed, lift_pid_runtime

    if abs(lift_error) < lift_integral_threshold:
        accumulated_lift_error += lift_error
    if lift_error * previous_lift_error < 0:
        accumulated_lift_error = 0

    lift_output = lift_kp * lift_error + lift_ki * accumulated_lift_error + lift_kd * (lift_error - previous_lift_error)
    previous_lift_error = lift_error

    if abs(lift_error) < lift_settle_error:
        lift_settle_time_passed += 10
    else:
        lift_settle_time_passed = 0

    lift_pid_runtime += 10
    return lift_output

# --- Drivetrain Control Functions ---
def drive_hold():
    left_motor.stop(HOLD)
    left_motor_2.stop(HOLD)
    left_motor_3.stop(HOLD)
    right_motor.stop(HOLD)
    right_motor_2.stop(HOLD)
    right_motor_3.stop(HOLD)

def drive_brake():
    left_motor.stop(BRAKE)
    left_motor_2.stop(BRAKE)
    left_motor_3.stop(BRAKE)
    right_motor.stop(BRAKE)
    right_motor_2.stop(BRAKE)
    right_motor_3.stop(BRAKE)

def drive_coast():
    left_motor.stop(COAST)
    left_motor_2.stop(COAST)
    left_motor_3.stop(COAST)
    right_motor.stop(COAST)
    right_motor_2.stop(COAST)
    right_motor_3.stop(COAST)

def set_drive_voltage(left_drive_volt, right_drive_volt=None):
    if right_drive_volt is None:
        right_drive_volt = left_drive_volt

    left_motor.spin(FORWARD, left_drive_volt, VOLT)
    left_motor_2.spin(FORWARD, left_drive_volt, VOLT)
    left_motor_3.spin(FORWARD, left_drive_volt, VOLT)
    right_motor.spin(FORWARD, right_drive_volt, VOLT)
    right_motor_2.spin(FORWARD, right_drive_volt, VOLT)
    right_motor_3.spin(FORWARD, right_drive_volt, VOLT)

"""## Odometry"""

# --- Odometry ---
# Tracking Sensor Variables
forwards_tracker_distance = 0.625
sideways_tracker_distance = -1.3125
forwards_tracker_inches_per_degree = 0.01745
sideways_tracker_inches_per_degree = 0.01745
previous_forward_tracker_reading = 0
previous_sideways_tracker_reading = 0

# Positioning Variables
absolute_global_X = 0
absolute_global_Y = 0
previous_global_X = 0
previous_global_Y = 0
absolute_heading_degrees = 0
absolute_heading_radians = 0
previous_heading_radians = 0

def update_tracking_sensors():
    global previous_forward_tracker_reading, previous_sideways_tracker_reading
    global absolute_heading_degrees, absolute_heading_radians, previous_heading_radians

    current_forward_tracker_reading = forward_tracker.position(DEGREES) * forwards_tracker_inches_per_degree
    current_sideways_tracker_reading = sideways_tracker.position(DEGREES) * sideways_tracker_inches_per_degree
    absolute_heading_degrees = reduce_angle_0_to_360(inertial_sensor.heading(DEGREES))
    absolute_heading_radians = convert_to_radians(absolute_heading_degrees)

    delta_forward_tracker = current_forward_tracker_reading - previous_forward_tracker_reading
    delta_sideways_tracker = current_sideways_tracker_reading - previous_sideways_tracker_reading
    delta_heading_radians = absolute_heading_radians - previous_heading_radians

    previous_forward_tracker_reading = current_forward_tracker_reading
    previous_sideways_tracker_reading = current_sideways_tracker_reading
    previous_heading_radians = absolute_heading_radians

    return delta_forward_tracker, delta_sideways_tracker, delta_heading_radians

def update_robot_position():
    global absolute_global_X, absolute_global_Y, previous_global_X, previous_global_Y, previous_heading_radians

    delta_forward_tracker, delta_sideways_tracker, delta_heading_radians = update_tracking_sensors()

    if delta_heading_radians == 0:
        local_x_position = delta_sideways_tracker
        local_y_position = delta_forward_tracker
    else:
        local_x_position = (2 * math.sin(delta_heading_radians / 2)) * ((delta_sideways_tracker / delta_heading_radians) + sideways_tracker_distance)
        local_y_position = (2 * math.sin(delta_heading_radians / 2)) * ((delta_forward_tracker / delta_heading_radians) + forwards_tracker_distance)

    if local_x_position == 0 and local_y_position == 0:
        local_polar_angle = 0
        local_polar_length = 0
    else:
        local_polar_angle = math.atan2(local_y_position, local_x_position)
        local_polar_length = math.sqrt(local_x_position**2 + local_y_position**2)

    global_polar_angle = local_polar_angle - previous_heading_radians - (delta_heading_radians / 2)

    delta_global_x = local_polar_length * math.cos(global_polar_angle)
    delta_global_y = local_polar_length * math.sin(global_polar_angle)

    absolute_global_X = previous_global_X + delta_global_x
    absolute_global_Y = previous_global_Y + delta_global_y

    previous_global_X = absolute_global_X
    previous_global_Y = absolute_global_Y

def set_position(current_x, current_y, current_heading_degrees):
    global previous_forward_tracker_reading, previous_sideways_tracker_reading
    global previous_global_X, previous_global_Y, absolute_global_X, absolute_global_Y
    global absolute_heading_degrees, absolute_heading_radians, previous_heading_radians

    forward_tracker.set_position(0, DEGREES)
    sideways_tracker.set_position(0, DEGREES)
    inertial_sensor.set_heading(current_heading_degrees, DEGREES)

    previous_forward_tracker_reading = 0
    previous_sideways_tracker_reading = 0

    update_tracking_sensors()
    update_robot_position()

    previous_global_X = current_x
    previous_global_Y = current_y
    absolute_global_X = current_x
    absolute_global_Y = current_y
    absolute_heading_degrees = current_heading_degrees
    absolute_heading_radians = convert_to_radians(current_heading_degrees)
    previous_heading_radians = absolute_heading_radians

def track_position():
    while True:
        update_robot_position()
        brain.screen.set_cursor(2, 2)
        brain.screen.print("X Position: {:.2f}".format(absolute_global_X))
        brain.screen.set_cursor(4, 2)
        brain.screen.print("Y Position: {:.2f}".format(absolute_global_Y))
        time.sleep(0.01)

def drive_to(desired_x_position, desired_y_position, drive_max_voltage=8, turn_max_voltage=6, drive_settle_time=500, drive_timeout=2000):
    global drive_settle_time_passed, drive_pid_runtime

    drive_settle_time_passed = 0
    drive_pid_runtime = 0

    while drive_settle_time_passed < drive_settle_time and drive_pid_runtime < drive_timeout:
        drive_error = math.sqrt((desired_x_position - absolute_global_X)**2 + (desired_y_position - absolute_global_Y)**2)
        turn_error = reduce_angle_negative_180_to_180(convert_to_degrees(math.atan2(desired_x_position - absolute_global_X, desired_y_position - absolute_global_Y)) - absolute_heading_degrees)

        drive_output = drive_pid(drive_error)

        heading_scale_factor = math.cos(convert_to_radians(turn_error))
        drive_output *= heading_scale_factor

        turn_error = reduce_angle_negative_90_to_90(turn_error)
        turn_output = turn_pid(turn_error)

        drive_settle_error = 2  # This should be defined or passed as an argument
        if drive_error < drive_settle_error:
            turn_output = 0

        drive_output = limit_input_min_and_max(drive_output, -abs(heading_scale_factor) * drive_max_voltage, abs(heading_scale_factor) * drive_max_voltage)
        turn_output = limit_input_min_and_max(turn_output, -turn_max_voltage, turn_max_voltage)

        set_drive_voltage(drive_output + turn_output, drive_output - turn_output)
        time.sleep(0.01)

    drive_hold()

def turn_to_angle(desired_angle, turn_max_voltage=6, turn_settle_time=500, turn_timeout=2000):
    global turn_settle_time_passed, turn_pid_runtime

    turn_settle_time_passed = 0
    turn_pid_runtime = 0

    while turn_settle_time_passed < turn_settle_time and turn_pid_runtime < turn_timeout:
        turn_error = reduce_angle_negative_180_to_180(desired_angle - absolute_heading_degrees)
        turn_output = turn_pid(turn_error)
        turn_output = limit_input_min_and_max(turn_output, -turn_max_voltage, turn_max_voltage)
        set_drive_voltage(turn_output, -turn_output)
        time.sleep(0.01)

    drive_hold()

def turn_to_point(desired_x_position, desired_y_position, turn_max_voltage=6, turn_settle_time=500, turn_timeout=2000):
    global turn_settle_time_passed, turn_pid_runtime

    turn_settle_time_passed = 0
    turn_pid_runtime = 0

    while turn_settle_time_passed < turn_settle_time and turn_pid_runtime < turn_timeout:
        turn_error = reduce_angle_negative_180_to_180(convert_to_degrees(math.atan2(desired_x_position - absolute_global_X, desired_y_position - absolute_global_Y)) - absolute_heading_degrees)
        turn_output = turn_pid(turn_error)
        turn_output = limit_input_min_and_max(turn_output, -turn_max_voltage, turn_max_voltage)
        set_drive_voltage(turn_output, -turn_output)
        time.sleep(0.01)

    drive_hold()

def claw(state):
    if state:
        claw_piston.set(True)
    else:
        claw_piston.set(False)


def autoIntakePin(type):
    if type:
        claw_wrist.spin_to_position(825, DEGREES, 95, PERCENT)
        lift.spin_to_position(655, DEGREES, 95, PERCENT)
        wait(1, SECONDS)
    else:
        lift.spin_to_position(1050, DEGREES, 95, PERCENT)
        claw_wrist.spin_for(REVERSE, 0.5, SECONDS, 95, PERCENT)

def uptakePin():
    wait(1, SECONDS)
    
     
def dance():
    repetition = 0
    left_motor.set_velocity(-75,PERCENT)
    left_motor_2.set_velocity(-75,PERCENT)
    left_motor_3.set_velocity(-75,PERCENT)
    right_motor.set_velocity(75,PERCENT)
    right_motor_2.set_velocity(75,PERCENT)
    right_motor_3.set_velocity(75,PERCENT)
    while(repetition == 5):
        lift.spin_for(FORWARD,1.25,SECONDS)
        lift.spin_for(REVERSE,1.25,SECONDS)
        repetition = repetition + 1

def lift_to_position(target_position, lift_max_voltage=8, lift_settle_time=500, lift_timeout=2000):
    global accumulated_lift_error, previous_lift_error, lift_settle_time_passed, lift_pid_runtime

    accumulated_lift_error = 0
    previous_lift_error = 0
    lift_settle_time_passed = 0
    lift_pid_runtime = 0

    while lift_settle_time_passed < lift_settle_time and lift_pid_runtime < lift_timeout:
        lift_error = target_position - lift.position(DEGREES)
        lift_output = lift_pid(lift_error)
        lift_output = limit_input_min_and_max(lift_output, - lift_max_voltage, lift_max_voltage)
        lift.spin(FORWARD, lift_output, VOLT)
        time.sleep(0.01)

    lift.stop(HOLD)

def resetLift():
    """
    while lift.torque() <= 1:
        lift.spin(REVERSE, 95, PERCENT)
        wait(0.5, SECONDS)
        print("Lowering...")
    """
    lift.spin(REVERSE, 95, PERCENT)
    wait(1, SECONDS)
    print("Finished Function")
    lift.stop(COAST)
    lift.set_position(0, DEGREES)

def scoreGroup(groupNumber):
    if(groupNumber != 0):
        lift.spin_to_position(groupNumber*525, DEGREES, 95, PERCENT)#Placeholder values, will need to be tuned
        wait(500, MSEC)
        claw_wrist.spin(FORWARD, 95, PERCENT)
        wait(250, MSEC)
        claw_wrist.stop(HOLD)
        wait(500, MSEC)
        set_drive_voltage(4)
        wait(500, MSEC)
        lift.spin(REVERSE, 60, PERCENT)
        wait(400,MSEC)
        claw(True)
    elif(groupNumber == 0):
        lift.spin_to_position(250, DEGREES, 95, PERCENT)#Placeholder values, will need to be tuned
        wait(500, MSEC)
        claw_wrist.spin(FORWARD, 95, PERCENT)
        wait(250, MSEC)
        claw_wrist.stop(HOLD)
        wait(500, MSEC)
        set_drive_voltage(4)
        wait(500, MSEC)
        lift.spin(REVERSE, 60, PERCENT)
        wait(400,MSEC)
        claw(True)
    else:
        print("AAAAAA. WE'RE DYING. GOODBYE WORLD")
        pass
def grabGroup():
    time.sleep(0.5)
    claw(True)
    lift.spin(FORWARD, 95, PERCENT)




"""## Auton Routes"""
def Skills_8():
    drive_to(0,80)
    wait(3,SECONDS)
    drive_brake()
def all_red_half_wp():
    intake.spin(FORWARD, 95, PERCENT)
    #Turning to score preloads
    turn_to_point(-24,24)
    #Scoring the preload
    drive_to(-20, 20)
    dropPin()
    #Turning to pick up the next group
    turn_to_point(-24,0)
    #Grabbing the wall group
    drive_to(-24, 4)
    grabGroup()
    #Turning to score the second group
    turn_to_point(-24,24)
    #Scoring the second group
    set_drive_voltage(5)
    time.sleep(0.5, MSEC)
    scoreGroup(1)
    #Turning to pick up the next group in back left corner
    set_drive_voltage(-5)
    time.sleep(0.5, MSEC)
    turn_to_point(-48,12)
    drive_to(-48, 24)
    #Pickup just pin
    lift_to_position(45) #Placeholder value, will need to be tuned, used for the general lifting position for picking up just a pin.
    claw(True) #Closes the claw to grab the pin, will need to be tuned
    #knock over and move empty cup out of the way
    set_drive_voltage(5)
    time.sleep(0.25, MSEC)
    turn_to_angle(-180)
    turn_to_angle(0)
    #Score the pin in the left side goal
    drive_to(-48, 48)
    dropPin()
    #Backup and turn to pick up the last group in the middle left corner
    set_drive_voltage(-5)
    time.sleep(1, MSEC)
    turn_to_point(-24,48)
    #Driving to pin group to pick it up
    drive_to(-24,48)
    grabGroup()
    #Turning to score the last group
    turn_to_point(-48,48)
    set_drive_voltage(5)
    time.sleep(2, MSEC)
    #Driving to toggle
    set_drive_voltage(-5)
    time.sleep(1, MSEC)
    drive_to(-72, 70)
    intake.stop(HOLD)

"""Red Right Route"""
def red_right():
    set_position(0,8,0)

    #Toggle twice
    lift_to_position(1800)
    claw_wrist.spin(FORWARD,95, PERCENT)
    wait(300, MSEC)
    claw_wrist.stop
    lift_to_position(-400)
    set_drive_voltage(-8)
    wait(.5,SECONDS)
    drive_coast()
    lift_to_position(1080, 8, 250, 1000)

    #Drive first pin score
    drive_to(0,20)
    turn_to_angle(90)

    #Align Wrist for score
    claw_wrist.spin(FORWARD, 2, PERCENT)
    wait(175, MSEC)
    claw_wrist.stop(HOLD)

    #Continue driving to Score
    drive_to(14.5,26)
    lift.stop(HOLD)
    wait(.2,SECONDS)
    lift_to_position(-400,8,250,1000)
    claw_piston.set(True)

    #Backing off first goal to grab pin-cup group
    lift_to_position(-380) #Position of lift to grab cup
    set_drive_voltage(-6)
    wait(200, MSEC)
    

    #turn to the wall group and grab
    turn_to_angle(-45,5)
    drive_to(-16,6)
    #grab group
    
    #back up and score group
    set_drive_voltage(-4)
    wait(.2,SECONDS)
    drive_coast()
    turn_to_angle(135)
    scoreGroup(1)
    
    #drive to last group, grab, and score
    turn_to_angle(-90)
    drive_to(-36, 12)
    turn_to_angle(45)
    #grab group
    turn_to_angle(90)
    scoreGroup(2)
    turn_to_point(72,12)
    
    #drive to the matchload
    set_drive_voltage(-6)
    wait(2,SECONDS)
    drive_coast()

"""
    #Align to pick up pin-cup group
    claw_wrist.spin(REVERSE, 65, PERCENT)
    wait(175, MSEC)
    claw_wrist.stop(HOLD)
    turn_to_point(-24,40)
    drive_to(-16,38,3)

    #Scoring Second Group
    claw(False)
    wait(200, MSEC)
    turn_to_point(-20,30)
    drive_to(-14.75,25.75)

    #Align Wrist for score
    claw_wrist.spin(FORWARD, 95, PERCENT)
    wait(175, MSEC)
    claw_wrist.stop(HOLD)

    #Score
    lift.stop(HOLD)
    wait(.2,SECONDS)
    lift_to_position(-400,8,250,1000)
    claw_piston.set(True)
    """

def simple_left():
    set_position(0,8,0)
    
    #toggle twice
    
    #put preload into wall cup
    turn_to_angle(90)
    #drop pin
    set_drive_voltage(-2)
    wait(.2,SECONDS)
    drive_coast
    #grab group

    #Score preload in cup
    turn_to_angle(-45)
    drive_to(20,20)
    scoreGroup(1)

    #Move to wall group and score
    turn_to_angle(90)
    set_drive_voltage(3)
    wait(.5, SECONDS)
    drive_coast()
    #grab wall group
    set_drive_voltage(-3)
    wait(.5,SECONDS)
    drive_coast()
    turn_to_angle(-90)
    scoreGroup(2)

def one_quad():

    #Auton for one quadrant 4 pin

    #Score preload
    #toggle (drive out if needed)
    turn_to_angle(-45)
    set_drive_voltage(5)
    wait(.4, SECONDS)
    drive_coast()
    scoreGroup(0)
    #Grab wall group and score
    turn_to_angle(90)
    #grab wall group (drive forward if need)
    turn_to_angle(90)
    scoreGroup(1)

    #Drive to, grab, then score wall group
    #Drive to wall group
    turn_to_point(24,0)
    drive_to(16,6)
    #Grab wall group
    turn_to_angle(-45)
    scoreGroup(1)

def skils_v2():
    pins_L = 1
    pins_R = 1
    #Score preload
    #!!! Set bot at 45 degree angle 


    #toggle
    set_drive_voltage(5)
    wait(.5, SECONDS)
    drive_coast()
    set_drive_voltage(-5)
    wait(.2, SECONDS)
    drive_coast()
    #Move to matchload
    drive_to(56,12)
    turn_to_angle(90)
    set_drive_voltage(5)
    wait(.5,SECONDS)
    drive_coast()
    #Cook (score 6 pins)
    while(pins_L <= 7):
        #intake with claw
        set_drive_voltage(-5)
        wait(.2,SECONDS)
        drive_coast()
        drive_to(32,16)
        scoreGroup(pins_L)
        drive_to(56,12)
        turn_to_angle(75)
        pins_L = pins_L + 1
    #intake with claw
    turn_to_angle(160)
    drive_to(52,44)
    scoreGroup(0)
    turn_to_angle(90)
    #grab wall group. Drive if needed
    turn_to_angle(-90)
    scoreGroup(1)
    drive_to(52,30)
    #grab group
    turn_to_angle(90)
    scoreGroup(2)




""    
#butt booty
# - Beatrice Montania
""

#def red_left():
    #continue

    
#def four_skills(): 
    #wait(1,SECONDS)
    #continue 

"""Skills Route V1"""
def skills_route_v1():
    brain.screen.print("yolo")
    set_position(0,5)
    intake.spin(FORWARD,95,PERCENT)
# Toggles bottom toggle to red   
    #toggle(2)
# Drives to bottom red goal and deposits yellow preload
    turn_to_point(-24, 24)
    drive_to(-20,20)
    dropPin()
# Drives to bottom yellow pin & cone and picks it up
    turn_to_point(-24,0)
    drive_to(-20, 4)
    grabGroup()
# Scores yellow pin and cone
    turn_to_point(-20, 20)
    drive_to(-20,20)
    turn_to_point(-24, 24)
    scoreGroup(1)
# Drives to left yellow pin & cone and grabs it
    turn_to_point(-44,22)
    drive_to(-44,22)
    turn_to_point(-48,24)
    grabGroup()
# Turns back to goal, drives to it, then scores
    turn_to_point(-28,20)
    drive_to(-28,20)
    turn_to_point(-24,24)
    scoreGroup(2)
# Moves to top yellow pin & cone and grabs it
    turn_to_point(-28,48)
    drive_to(-28,44)
    turn_to_point(-24,48)
    grabGroup()
# Drives to goal and scores pin & cone set
    turn_to_point(-24,24)
    drive_to(-26,26)
    turn_to_point(24,-24)
    scoreGroup(3)
# Drives to matchload to grab pin, yellow up
    #matchload
    turn_to_point(-72,12)
    drive_to(-70,12)
    grabGroup
# Turns to top red goal and drives to it
    turn_to_point(-48,48)
    drive_to(-50,46)
# Scores and drives to bottom left pin & cone
    dropPin()
    turn_to_point(-72,48)
    drive_to(-70,48)
# Grabs the bottom left pin & cone and scores   
    grabGroup()
    turn_to_point(-70,48)
    drive_to(-70,48) 
    turn_to_point(-72,48)
    scoreGroup(1)
# Toggles!
    turn_to_point(-72,65)
    drive_to(-72,65)
    #toggle(2)
# grabs top left pin & cup and scores it
    turn_to_point(-72, 96)
    # pin out of top of the cup
    grabGroup(0)
    turn_to_point(-48,96)
    drive_to(-50,96)
    dropPin()
# grabs a cup then a top left plus pin and scores it
    turn_to_point(-50,130)
    drive_to(-50,126)
    turn_to_point(-50, 120)
    drive_to(-50,130)
    turn_to_point(-50,96)
    drive_to(-50,96)
    turn_to_point(-48,96)
    scoreGroup(1)
# grabs pin & cup from right plus and scores
    drive_to(-50, 126)
    turn_to_point(-58,130)
    drive_to(-48,130)
    turn_to_point(-48,96)
    drive_to()
    scoreGroup(2)
# grabs pin & cone to the right of the goal.
    drive_to(-26,100)
    turn_to_point(-26,120)
    drive_to(-26,96)
    turn_to_point(-48,96) 
    drive_to(-24,96)
    drive_to(-44,96)
    scoreGroup(3)
# crosses to blue and grabs the top pin and scores
    turn_to_point(-24,100) 
    drive_to(-22,100)
    turn_to_angle(180)
    drive_to(-24,100)
    turn_to_point(-24,130)
    drive_to(-22,130)
    dropPin()
# goes around the goal and grabs pin then a cone on wall
    drive_to(-36,130)
    drive_to(-24,150)
    grabGroup()
    turn_to_point(-24,130)
    drive_to(-20,134)
    turn_to_point(-24,130)
    scoreGroup(1)
# grabs cone then last pin from plus and scores
    turn_to_point(-23,144)
    drive_to(-23,142)
    grabGroup()
    turn_to_point(-16, 96)
    drive_to(-16, 96)
    turn_to_point(-20,96)
    turn_to_point()
    drive_to(-20,96)
    turn_to_point(-24,130)
    drive_to(-22,130)
    scoreGroup()
# Toggles!
    turn_to_point(0,144)
    drive_to(0, 139)
    #toggle(2)
# Grab center pin and score in blue goal
    turn_to_point(0, 96)
    drive_to(0, 100)
    grabGroup()
    turn_to_point(24,120)
    drive_to(22,120)
    scoreGroup(1)
# Drive up and grab pin group to score
    turn_to_point(24,144)
    drive_to(22,140)
    grabGroup()
    turn_to_point(24,120)
    drive_to(22,116)
    scoreGroup(2)
# Drive down and grab pin group to score
    turn_to_point(24,96)
    drive_to(22,96)
    grabGroup()
    turn_to_point(24,120)
    drive_to(22,96)
    scoreGroup(2)
# Drive right and grab pin group to score
    drive_to(28,116)
    turn_to_point(48,120)
    drive_to(46,116)
    grabGroup()
    turn_to_point(24, 120)
    drive_to (26, 116)
    scoreGroup(3)
# Drive to top right toggle and grab match load
    turn_to_point(72,134)
    drive_to(72,134)
    grabGroup
# Drive to blue goal and score pin
    turn_to_point(48,96)
    drive_to(48,96)
    scoreGroup(0)
# Drive to wall to grab group then score
    turn_to_point(72,96)
    drive_to(72,96)
    grabGroup
    turn_to_point(48,96)
    drive_to(48,96)
    scoreGroup
# Toggles!
    turn_to_point(72,72)
    drive_to(70,70)
    #toggle(2)
# Drive to right plus pin to pick it up and score
    turn_to_point(48,24)
    drive_to(48,28)
    grabGroup
    turn_to_point(48,48)
    drive_to(44,44)
    scoreGroup(0)
# Grab pin group off wall and score
    turn_to_point(72,48)
    drive_to(72,48)
    grabGroup
    turn_to_point(48,48)
    drive_to(48,44)
    scoreGroup(1)
# Grab remaining cup off wall and grab top plus pin
    turn_to_point(72,50)
    drive_to(72,48)
    grabGroup
    turn_to_point(24,48)
    drive_to(24,50)
    grabGroup
    turn_to_point(48,48)
    drive_to(48,46)
    scoreGroup(2)
# Grab right blue off top plus and score
    turn_to_point(24,48)
    drive_to(28,48)
    grabGroup
    turn_to_point(24,24)
    drive_to(24,28)
    scoreGroup(0)
# Grab bottom red group and score
    turn_to_point(24,48)
    drive_to(24,44)
    grabGroup
    turn_to_point(24,24)
    drive_to(24,28)
    scoreGroup(1)
# Grab group by the wall and score
    turn_to_point(24,0)
    drive_to(24,4)
    grabGroup
    turn_to_point(24,24)
    drive_to(24,20)
    scoreGroup(2)
# DONE
    intake.stop(HOLD)

"""5in Code"""
def five_in():
    set_position(0, 0, 0)
    set_drive_voltage(5)
    wait(1000, MSEC)


def intake_pin_grab():
    claw(False)
    claw_wrist.spin_to_position(0, DEGREES, 95, PERCENT)
    wait(500, MSEC)
    lift.spin_to_position(95, PERCENT)
    wait(500, MSEC)
    claw(True)
    wait(500, MSEC)
    lift.spin_to_position(-95, PERCENT)
    wait(500, MSEC)
    claw_wrist.spin_to_position(0, DEGREES, 95, PERCENT)
    wait(500, MSEC)

"""## Autonomous Code"""
# --- Main Program ---
def pre_autonomous():
    brain.screen.clear_screen()
    brain.screen.print("Pre-auton setup")
    inertial_sensor.calibrate()



def autonomous():
    track_position_thread = Thread(track_position)
    lift.spin_to_position(1020, DEGREES, 95, PERCENT)
    print("Initial Lift")
    claw_wrist.spin_to_position(800, DEGREES, 95, PERCENT)
    print("Claw Extenstion")
    resetLift()
    claw_wrist.set_position(0, DEGREES)
    
    
    #red_right()
"""### User Control"""

def user_control():
    # Make sure to start the position tracking thread
    set_position(0, 0, 0)
    drive_coast()
    


    while True:
        #Intaked Pin Macro
        #if controller.buttonUp.pressing():
        #    intake_pin_grab()
        #else:
        #    pass
        
        #Lift control
    
        if controller.buttonR1.pressing():
            lift.spin(FORWARD, 95, PERCENT)
        elif controller.buttonR2.pressing():
            lift.spin(REVERSE, 95, PERCENT)
        else:
            lift.stop(HOLD)

        #Control the claw motor
        if controller.buttonY.pressing():
            claw_wrist.spin(FORWARD, 75, PERCENT)
        elif controller.buttonX.pressing():
            claw_wrist.spin(REVERSE, 75, PERCENT)
        else:
            claw_wrist.stop(HOLD)

        #Control the intake
        if controller.buttonL1.pressing():
            intake.spin(FORWARD, 65, PERCENT)
            claw_motor.spin(REVERSE, 95, PERCENT)
        elif controller.buttonL2.pressing():
            intake.spin(REVERSE, 65, PERCENT)
            claw_motor.spin(FORWARD, 95, PERCENT)
        else:
            intake.stop(HOLD)
            claw_motor.stop(HOLD)
        #Control the claw wrist
        if controller.buttonDown.pressing():
            #claw_wrist.spin(FORWARD, 95, PERCENT)
            autoIntakePin(True)
        elif controller.buttonUp.pressing():
            autoIntakePin(False)
        #else:
           # continue

        #Drive Controls
        drive_forward = cubic(controller.axis3.position())
        drive_turn = 0.6 * cubic(controller.axis1.position())

        left_speed = 0.75 * (drive_forward + drive_turn)
        right_speed = 0.75 * (drive_forward - drive_turn)

        left_motor.spin(FORWARD, left_speed, PERCENT)
        right_motor.spin(FORWARD, right_speed, PERCENT)
        left_motor_2.spin(FORWARD, left_speed, PERCENT)
        right_motor_2.spin(FORWARD, right_speed, PERCENT)
        left_motor_3.spin(FORWARD, left_speed, PERCENT)
        right_motor_3.spin(FORWARD, right_speed, PERCENT)

        time.sleep(0.02)

"""#### Comp Code * ***Don't Touch*** *"""

# Competition setup
competition = Competition(user_control, autonomous)
pre_autonomous()