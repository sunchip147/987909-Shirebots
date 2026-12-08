# ---------------------------------------------------------------------------- #
#                                                                              #
#   Module:       main.py                                                      #
#   Author:       Sunch                                                        #
#   Created:      9/27/2025, 11:32:50 AM                                       #
#   Description:  V5 project                                                   #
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
left_motor = Motor(Ports.PORT1, GearSetting.RATIO_6_1, True)  #1
left_motor_2 = Motor(Ports.PORT6, GearSetting.RATIO_6_1, True)  #6
left_motor_3 = Motor(Ports.PORT20, GearSetting.RATIO_6_1, True)  #20
right_motor = Motor(Ports.PORT11, GearSetting.RATIO_6_1, False)  #11
right_motor_2 = Motor(Ports.PORT15, GearSetting.RATIO_6_1, False)
right_motor_3 = Motor(Ports.PORT12, GearSetting.RATIO_6_1, False)  #12

#Intake/scoring motors
lift = Motor(Ports.PORT13, GearSetting.RATIO_6_1, True)  #13
claw_wrist = Motor(Ports.PORT14, GearSetting.RATIO_6_1, True)  #4
intake = Motor(Ports.PORT3, GearSetting.RATIO_6_1, False)  #3
claw_motor = Motor(Ports.PORT4, GearSetting.RATIO_6_1, False)
#wrist pot
wrist_pot = Potentiometer(brain.three_wire_port.a)
#claw piston
claw_piston = DigitalOut(brain.three_wire_port.h)

# Odometry Sensors
inertial_sensor = Inertial(Ports.PORT21)
forward_tracker = Rotation(Ports.PORT5, False)
sideways_tracker = Rotation(Ports.PORT17, False)  #REMOVE THIS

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

#wrist PID Constants
wrist_kp = 10
wrist_ki = 0.05
wrist_kd = 52
# PID state (module level)
accumulated_wrist_error = 0
previous_wrist_error = 0
wrist_settle_time_passed = 0
wrist_pid_runtime = 0
wrist_position = 0

def wrist_pid(wrist_error, wrist_integral_threshold=50, wrist_settle_error=50):
    global accumulated_wrist_error, previous_wrist_error, wrist_settle_time_passed, wrist_pid_runtime

    if abs(wrist_error) < wrist_integral_threshold:
        accumulated_wrist_error += wrist_error
    if wrist_error * previous_wrist_error < 0:
        accumulated_wrist_error = 0

    wrist_output = wrist_kp * wrist_error + wrist_ki * accumulated_wrist_error + wrist_kd * (wrist_error - previous_wrist_error)
    previous_wrist_error = wrist_error

    if abs(wrist_error) < wrist_settle_error:
        wrist_settle_time_passed += 10
    else:
        wrist_settle_time_passed = 0

    wrist_pid_runtime += 10
    return wrist_output

#lift PID Constants
lift_kp = 7
lift_ki = 0.002
lift_kd = 12
# PID state (module level)
accumulated_lift_error = 0
previous_lift_error = 0
lift_settle_time_passed = 0
lift_pid_runtime = 0
lift_position = 0

def lift_pid(lift_error, lift_integral_threshold=50, lift_settle_error=50):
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

def wrist_update():
    global wrist_position
    while True:
        wrist_position = wrist_pot.value()
        wait(10, MSEC)

def autoIntakePin(type):
    wrist_thread = Thread(wrist_update)
    if type == False:
        lift.spin_to_position(700, DEGREES, 95, PERCENT, False)
        wait(250, MSEC)
        wrist_spin_to_position(2000)
        claw_wrist.stop(HOLD)
        lift.stop(HOLD)
        print("True Finished")
    if type == True:
        wrist_output = wrist_pid(wrist_position - 400)
        claw_wrist.spin(FORWARD, wrist_output, VOLT)
        wait(500, MSEC)
        claw_wrist.stop(HOLD)
        lift.spin_to_position(670, DEGREES, 95, PERCENT)
        lift.stop(HOLD)

def uptakePin():
    wait(1, SECONDS)

def dance():
    repetition = 0
    left_motor.set_velocity(-75, PERCENT)
    left_motor_2.set_velocity(-75, PERCENT)
    left_motor_3.set_velocity(-75, PERCENT)
    right_motor.set_velocity(75, PERCENT)
    right_motor_2.set_velocity(75, PERCENT)
    right_motor_3.set_velocity(75, PERCENT)
    while repetition < 5:
        lift.spin_for(FORWARD, 1.25, SECONDS)
        lift.spin_for(REVERSE, 1.25, SECONDS)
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
        lift_output = limit_input_min_and_max(lift_output, -lift_max_voltage, lift_max_voltage)
        lift.spin(FORWARD, lift_output, VOLT)
        time.sleep(0.01)

    lift.stop(HOLD)

def wrist_spin_to_position(target_position, wrist_max_voltage=8, wrist_settle_time=250, wrist_timeout=750):
    global accumulated_wrist_error, previous_wrist_error, wrist_settle_time_passed, wrist_pid_runtime, wrist_position

    accumulated_wrist_error = 0
    previous_wrist_error = 0
    wrist_settle_time_passed = 0
    wrist_pid_runtime = 0

    while wrist_settle_time_passed < wrist_settle_time and wrist_pid_runtime < wrist_timeout:
        wrist_error = wrist_position - target_position
        wrist_output = wrist_pid(wrist_error)
        wrist_output = limit_input_min_and_max(wrist_output, -wrist_max_voltage, wrist_max_voltage)
        claw_wrist.spin(FORWARD, wrist_output, VOLT)
        time.sleep(0.01)

    claw_wrist.stop(HOLD)

def loader_grap():
    liftThread1 = Thread(lift_to_position, (500,))
    claw_motor.spin(FORWARD, 95, PERCENT)

    wrist_spin_to_position(2380)
    #lift reset
    lift.spin_to_position(0, DEGREES, 95, PERCENT)
    lift.stop(COAST)
    lift.set_position(0, DEGREES)
    #resume
    set_drive_voltage(3)
    wait(0.5, SECONDS)
    drive_coast()
    wristThread = Thread(wrist_spin_to_position, (1100, 5))
    wait(0.65, SECONDS)
    drive_hold()

    #Backout
    set_drive_voltage(-4)
    wait(0.4, SECONDS)
    drive_coast()
    wristThread = Thread(wrist_spin_to_position, (2000, 6))
    lift_to_position(600)

    #kill threads
    wristThread.stop()
    liftThread1.stop()

def resetLift():
    lift.spin(REVERSE, 95, PERCENT)
    wait(1, SECONDS)
    print("Finished Function")
    lift.stop(COAST)
    lift.set_position(0, DEGREES)

def scoreGroup(liftHeight, goal_x = 0, goal_y = 0):
    if liftHeight != 0:
        scoreThread1 = Thread(drive_to, (goal_x, goal_y, 8, 6, 500, 800))
        lift.spin_to_position(liftHeight, DEGREES, 95, PERCENT)
        wait(500, MSEC)
        claw_motor.spin(REVERSE, 95, PERCENT)
        scoreThread2 = Thread(lift.spin_to_position, (700, DEGREES, 65, PERCENT))
        set_drive_voltage(-4)
        wait(0.5, SECONDS)
        scoreThread3 = Thread(claw_motor.stop)
        drive_coast()

    elif liftHeight == 0:
        lift.spin_to_position(20, DEGREES, 95, PERCENT)  #Placeholder values, will need to be tuned
        wait(500, MSEC)
        claw_motor.spin(REVERSE, 95, PERCENT)
        wait(750, MSEC)
        set_drive_voltage(-4)
        wait(0.5, SECONDS)
        drive_coast()
        wait(400, MSEC)
    else:
        print("AAAAAA. WE'RE DYING. GOODBYE WORLD")

def grabGroup():
    time.sleep(0.5)
    claw(True)
    lift.spin(FORWARD, 95, PERCENT)

"""## Auton Routes"""
def Skills_8():
    drive_to(0, 80)
    wait(3, SECONDS)
    drive_brake()

def all_red_half_wp():
    intake.spin(FORWARD, 95, PERCENT)
    #Turning to score preloads
    turn_to_point(-24, 24)
    #Scoring the preload
    drive_to(-20, 20)
    dropPin()
    #Turning to pick up the next group
    turn_to_point(-24, 0)
    #Grabbing the wall group
    drive_to(-24, 4)
    grabGroup()
    #Turning to score the second group
    turn_to_point(-24, 24)
    #Scoring the second group
    set_drive_voltage(5)
    wait(0.5, SECONDS)
    scoreGroup(1)
    #Turning to pick up the next group in back left corner
    set_drive_voltage(-5)
    wait(0.5, SECONDS)
    turn_to_point(-48, 12)
    drive_to(-48, 24)
    #Pickup just pin
    lift_to_position(45)  #Placeholder value, will need to be tuned
    claw(True)  #Closes the claw to grab the pin, will need to be tuned
    #knock over and move empty cup out of the way
    set_drive_voltage(5)
    wait(0.25, SECONDS)
    turn_to_angle(-180)
    turn_to_angle(0)
    #Score the pin in the left side goal
    drive_to(-48, 48)
    dropPin()
    #Backup and turn to pick up the last group in the middle left corner
    set_drive_voltage(-5)
    wait(1, SECONDS)
    turn_to_point(-24, 48)
    #Driving to pin group to pick it up
    drive_to(-24, 48)
    grabGroup()
    #Turning to score the last group
    turn_to_point(-48, 48)
    set_drive_voltage(5)
    wait(2, SECONDS)
    #Driving to toggle
    set_drive_voltage(-5)
    wait(1, SECONDS)
    drive_to(-72, 70)
    intake.stop(HOLD)

"""Red Right Route"""
def red_right():
    set_position(0, 8, 0)

    #Toggle twice
    lift_to_position(1800)
    claw_wrist.spin(FORWARD, 95, PERCENT)
    wait(300, MSEC)
    claw_wrist.stop()
    lift_to_position(-400)
    set_drive_voltage(-8)
    wait(.5, SECONDS)
    drive_coast()
    lift_to_position(1080, 8, 250, 1000)

    #Drive first pin score
    drive_to(0, 20)
    turn_to_angle(90)

    #Align Wrist for score
    claw_wrist.spin(FORWARD, 2, PERCENT)
    wait(175, MSEC)
    claw_wrist.stop(HOLD)

    #Continue driving to Score
    drive_to(14.5, 26)
    lift.stop(HOLD)
    wait(.2, SECONDS)
    lift_to_position(-400, 8, 250, 1000)
    claw_piston.set(True)

    #Backing off first goal to grab pin-cup group
    lift_to_position(-380)  #Position of lift to grab cup
    set_drive_voltage(-6)
    wait(200, MSEC)

    #turn to the wall group and grab
    turn_to_angle(-45, 5)
    drive_to(-16, 6)
    #grab group

    #back up and score group
    set_drive_voltage(-4)
    wait(.2, SECONDS)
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
    turn_to_point(72, 12)

    #drive to the matchload
    set_drive_voltage(-6)
    wait(2, SECONDS)
    drive_coast()

def simple_left():
    set_position(0, 8, 0)

    #toggle twice

    #put preload into wall cup
    turn_to_angle(90)
    #drop pin
    set_drive_voltage(-2)
    wait(.2, SECONDS)
    drive_coast()

    #grab group

    #Score preload in cup
    turn_to_angle(-45)
    drive_to(20, 20)
    scoreGroup(1)

    #Move to wall group and score
    turn_to_angle(90)
    set_drive_voltage(3)
    wait(.5, SECONDS)
    drive_coast()
    #grab wall group
    set_drive_voltage(-3)
    wait(.5, SECONDS)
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
    turn_to_point(24, 0)
    drive_to(16, 6)
    #Grab wall group
    turn_to_angle(-45)
    scoreGroup(1)

def skils_v2():
    set_position(0, 8, 180)
    pins_L = 3

    # TO DO: Plastic between ramp and claw, Toggles, License plates,
    # Replace battery wire, Zip tie wires down, Top guide

    #Start Toggle
    set_drive_voltage(4)
    wait(.2, SECONDS)
    set_drive_voltage(-4)
    wait(.2, SECONDS)
    set_drive_voltage(4)
    wait(0.2, SECONDS)
    set_drive_voltage(-7)
    wait(0.5, SECONDS)

    #Align to score preload
    turn_to_angle(90, 6, 400, 700)
    wrist_spin_to_position(2000, 8, 500, 1000)
    drive_to(24, 21, 8, 6, 500, 800)

    #Score and get off preload
    scoreGroup(0)
    set_drive_voltage(-5)
    wait(0.4, SECONDS)
    drive_coast()
    """
    #grab wallpin
    wrist_spin_to_position(2380)
    drive_to(10,14)
    turn_to_point(17,5)
    loader_grap()
    set_drive_voltage(-5)
    wait(0.3, SECONDS)
    drive_coast()

    #Score Wallpin
    lift_to_position(1400, 8, 500, 1000)
    turn_to_point(24,24)
    drive_to(24,24)
    #Drop pin, make function then thread <--- DO THIS
    claw_motor.spin(REVERSE, 95, PERCENT)
    wait(1, SECONDS)
    set_drive_voltage(-5)
    wait(0.6, SECONDS)
    """
    lift_to_position(700, 8, 500, 1000)

    #1st Field pin
    drive_to(-2, 30, 8, 6, 500, 600)
    drive_to(7, 35, 4, 6, 500, 2200)
    turn_to_point(23.5, 48)
    loader_grap()

    lift_to_position(1100, 8, 500, 800)  #make function then thread <--- DO THIS
    turn_to_point(24, 24, 6, 500, 800)
    drive_to(22, 24, 6, 6, 200, 800)

    claw_motor.spin(REVERSE, 95, PERCENT)
    wait(4, SECONDS)
    claw_motor.stop()
    #make function then thread <--- DO THIS Inbetween the last one

    #2nd Field Pin
    set_drive_voltage(-6)
    wait(0.6, SECONDS)
    drive_coast()
    turn_to_point(35, 32, 6, 500, 800)
    drive_to(32, 32, 8, 6, 200, 500)
    drive_to(32, 32, 4, 6, 200, 800)
    loader_grap()
    turn_to_point(24, 19)

    scoreGroup(1800, 24, 19)
    """ #This is the old code, ive added in the new scoreGroup function to replace this but if this dosent work go back to the old code <-------------------------

    lift_to_position(1800, 8, 500, 1000)
    drive_to(24, 19)

    scoreThread1 = (scoreGroup, (2))  # does nothing yet
    claw_motor.spin(REVERSE, 95, PERCENT)
    wait(4, SECONDS)
    claw_motor.stop()
    #Fun timess lolllll
    """
    set_drive_voltage(-3)
    wait(0.8, SECONDS)
    turn_to_point(54, 24, 6, 500, 700)

    #Move to matchload
    drive_to(54, 19, 8, 6, 500, 1000)
    turn_to_point(56, -50, 6, 500, 800)

    #Fix Claw to fit
    lift.spin_to_position(730, DEGREES, 95, PERCENT)
    wait(0.1, SECONDS)
    wrist_spin_to_position(400, 6, 250, 750)

    #Drive into match load
    set_drive_voltage(5)
    wait(0.8, SECONDS)
    drive_coast()

    #Cook (score 6 more pins)
    while pins_L <= 4:
        loader_grap()
        set_drive_voltage(-5)
        wait(.2, SECONDS)
        drive_coast()
        #ALL of this i have no idea its just the general idea of what to do, you will need to test and tune this <---------------------------------------------
        if pins_L == 4:
            scoreGroup(1900, 32, 16)
            break
        elif pins_L == 3:
            scoreGroup(2200, 32, 16)
            break
        elif pins_L == 2:
            scoreGroup(2400, 32, 16)
            break
        elif pins_L == 1:
            scoreGroup(2600, 32, 16)
            break

        #Turn to Match load
        turn_to_point(54, 24, 6, 500, 700)

        #Move to Match load
        drive_to(54, 19, 8, 6, 500, 1000)
        turn_to_point(56, -50, 6, 500, 800)
        pins_L = pins_L + 1

    #Scoring matchload pin
    claw_motor.spin_for(FORWARD, 1, SECONDS)
    turn_to_angle(160)
    drive_to(52, 44)
    scoreGroup(0)

    #Grab and score wall group
    turn_to_angle(90)
    claw_motor.spin_for(FORWARD, 1, SECONDS)
    turn_to_angle(-90)
    scoreGroup(1)

    #grab diagonal group and score
    drive_to(52, 30)
    claw_motor.spin_for(FORWARD, 1, SECONDS)
    turn_to_angle(90)
    scoreGroup(2)
    drive_to(52, 10)

    #last matchload grab and score
    claw_motor.spin_for(FORWARD, 1, SECONDS)
    drive_to(52, 36)
    turn_to_angle(-45)
    scoreGroup(3)

    #Park
    set_drive_voltage(-5)
    wait(.2, SECONDS)
    drive_to(0, 72)

    dance()

# NOTE: skills_route_v1 is an unfinished route and is not called.
# It was left out of this block-by-block rebuild; paste your original
# below this comment and indent its body once if you want to keep it.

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
    wrist_thead = Thread(wrist_update)

    skils_v2()
    #red_right()

"""### User Control"""

def user_control():
    # Make sure to start the position tracking thread
    set_position(0, 0, 0)
    drive_coast()
    wrist_thread = Thread(wrist_update)

    while True:
        #Lift control
        if controller.buttonR1.pressing():
            lift.spin(FORWARD, 95, PERCENT)
        elif controller.buttonR2.pressing():
            lift.spin(REVERSE, 95, PERCENT)
        else:
            lift.stop(HOLD)

        #Control the claw wrist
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
            intake.stop()
            claw_motor.stop()

        #Macros
        if controller.buttonDown.pressing():
            lift.spin_to_position(730, DEGREES, 95, PERCENT)
            wait(0.1, SECONDS)
            wrist_spin_to_position(400, 6)
        elif controller.buttonUp.pressing():
            lift_to_position(700, 8, 6)
            wrist_spin_to_position(2000, 6)
            claw_motor.spin(FORWARD, 95, PERCENT)
            wait(0.2, SECONDS)
            claw_motor.stop(COAST)
        elif controller.buttonRight.pressing():
            pass

        if controller.buttonLeft.pressing():
            set_drive_voltage(-7)
            wait(0.15, SECONDS)
            drive_coast()
            loader_grap()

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