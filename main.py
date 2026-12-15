# ---------------------------------------------------------------------------- #
# Course:      CS1424 Course Project Assignment
# Project:     Autonomous Pick-and-Place and Navigation Challenge (VEX EXP)
# Language:    VEXcode EXP Python
# Team Layout: Group A (Navigation & Sensing: A1, A2, A3)
#              Group B (Manipulation & Control: B1, B2, B3)
# Description: Fully autonomous VEX EXP robot program that navigates a course
#              with obstacles, picks up an object, transports it to a drop zone,
#              places it accurately, and returns to the start zone.
# ---------------------------------------------------------------------------- #

from vex import *

# ============================================================================ #
# 0. HARDWARE CONFIGURATION
# Note: Verify port numbers and reversal flags against the lab VEX EXP robot.
# ============================================================================ #
brain = Brain()
brain_inertial = Inertial()

# Drivetrain motors (Group A)
left_drive = Motor(Ports.PORT1, False)
right_drive = Motor(Ports.PORT6, True)

# SmartDrive combines left/right drive motors with the EXP Inertial Sensor
drivetrain = SmartDrive(
    left_drive,
    right_drive,
    brain_inertial,
    200,   # wheelTravel (mm)
    210,   # trackWidth (mm)
    130,   # wheelBase (mm)
    MM,
    1      # externalGearRatio
)

# Onboard distance sensor for obstacle detection (Group A - A1)
distance_sensor = Distance(Ports.PORT3)

# Manipulator motors for arm and claw (Group B - B1)
arm_motor = Motor(Ports.PORT4, False)
claw_motor = Motor(Ports.PORT5, False)

# ============================================================================ #
# 1. TUNABLE CONSTANTS & CALIBRATION PARAMETERS
# ============================================================================ #
# --- Group A parameters (Navigation & Sensing) ---
DEFAULT_SPEED = 40          # Default driving speed (%)
TURN_SPEED = 30             # Default turning speed (%)
OBSTACLE_THRESHOLD_MM = 200 # Obstacle detection threshold (mm)
AVOID_TURN_ANGLE = 45       # Avoidance turn angle (degrees)
AVOID_CLEARANCE_MM = 250    # Distance moved past obstacle before realigning (mm)
PICKUP_DISTANCE_MM = 1000   # Distance from start zone to pickup zone (mm)
DROP_DISTANCE_MM = 1000     # Distance from pickup zone to drop zone (mm)

# --- Group B parameters (B1: Arm & Claw Calibration, Gear Ratio & Limits) ---
# Standard VEX EXP Clawbot uses a 5:1 external gear ratio (12T -> 60T) on the arm
ARM_GEAR_RATIO = 5.0        # Motor rotations per 1 arm rotation (adjust if 1:1 or 3:1)
CLAW_GEAR_RATIO = 1.0       # Direct drive claw gear ratio

# Safe arm angles (in arm output degrees; multiplied by ARM_GEAR_RATIO for motor)
ARM_MIN_DEG = 0             # Lower software limit / zero resting angle (degrees)
ARM_MAX_DEG = 65            # Upper software limit to prevent overextension (degrees)
ARM_DOWN_DEG = 0            # Target arm angle for pick-up and placement (degrees)
ARM_UP_DEG = 45             # Target arm angle for lifting & safe transport (degrees)

# Safe claw angles (degrees)
CLAW_MIN_DEG = 0            # Fully open lower limit (degrees)
CLAW_MAX_DEG = 70           # Maximum closed limit to prevent stall/damage (degrees)
CLAW_OPEN_DEG = 0           # Target claw angle when open (degrees)
CLAW_CLOSE_DEG = 55         # Target claw angle when gripping object (degrees)

# Motor speed & torque safety limits (%)
ARM_SPEED_PCT = 30          # Controlled arm speed for smooth lifting (%)
CLAW_SPEED_PCT = 40         # Controlled claw speed for steady grip (%)
ARM_TORQUE_LIMIT = 60       # Torque cap for arm motor (%)
CLAW_TORQUE_LIMIT = 40      # Torque cap for claw motor to avoid crushing object (%)

# ============================================================================ #
# 2. INTER-GROUP COMMUNICATION (EVENTS & SYNCHRONIZATION)
# ============================================================================ #
pickup_zone_event = Event()  # Broadcast by Group A at pickup zone
drop_zone_event = Event()    # Broadcast by Group A at drop zone

manipulation_done = False    # Handshake flag so Group A waits for Group B
mission_log = []             # Motor power & timing log (Group B - B2)


# ============================================================================ #
# UTILITY: EXP BRAIN SCREEN DEBUGGING (Group A - A3)
# ============================================================================ #
def display_status(line1, line2=""):
    """Display live status messages on the VEX EXP Brain screen."""
    brain.screen.clear_screen()
    brain.screen.set_cursor(1, 1)
    brain.screen.print(line1)
    if line2:
        brain.screen.set_cursor(2, 1)
        brain.screen.print(line2)


# ============================================================================ #
# GROUP A — A1: SENSOR CALIBRATION & OBSTACLE AVOIDANCE
# ============================================================================ #
def calibrate_sensors():
    """[A1] Calibrate Inertial Sensor and verify initial distance & heading."""
    display_status("A1: Calibrating", "Keep robot still")
    brain_inertial.calibrate()
    while brain_inertial.is_calibrating():
        wait(50, MSEC)

    dist_mm = distance_sensor.object_distance(MM)
    heading_deg = brain_inertial.heading(DEGREES)
    display_status(
        "Dist: " + str(round(dist_mm, 1)) + " mm",
        "Head: " + str(round(heading_deg, 1)) + " deg"
    )
    wait(1000, MSEC)


def is_obstacle_ahead():
    """[A1] Return True if an obstacle is closer than OBSTACLE_THRESHOLD_MM."""
    if distance_sensor.is_object_detected():
        return distance_sensor.object_distance(MM) < OBSTACLE_THRESHOLD_MM
    return False


def avoid_obstacle():
    """[A1] Stop and steer smoothly around an obstacle within 200 mm."""
    display_status("A1: Obstacle!", "Avoiding...")
    stop_motors()
    wait(200, MSEC)

    turn_right(AVOID_TURN_ANGLE)
    move_forward(AVOID_CLEARANCE_MM, DEFAULT_SPEED)
    turn_left(AVOID_TURN_ANGLE)
    display_status("A1: Path Clear", "Resuming...")


# ============================================================================ #
# GROUP A — A2: BASIC MOVEMENT FUNCTIONS
# ============================================================================ #
def move_forward(distance, speed=DEFAULT_SPEED):
    """[A2] Drive forward a specified distance (mm) at a given speed (%)."""
    drivetrain.set_drive_velocity(speed, PERCENT)
    drivetrain.drive_for(FORWARD, distance, MM, wait=True)


def move_reverse(distance, speed=DEFAULT_SPEED):
    """[A2] Drive in reverse a specified distance (mm) at a given speed (%)."""
    drivetrain.set_drive_velocity(speed, PERCENT)
    drivetrain.drive_for(REVERSE, distance, MM, wait=True)


def turn_left(angle, speed=TURN_SPEED):
    """[A2] Turn left by a specified angle (degrees)."""
    drivetrain.set_turn_velocity(speed, PERCENT)
    drivetrain.turn_for(LEFT, angle, DEGREES, wait=True)


def turn_right(angle, speed=TURN_SPEED):
    """[A2] Turn right by a specified angle (degrees)."""
    drivetrain.set_turn_velocity(speed, PERCENT)
    drivetrain.turn_for(RIGHT, angle, DEGREES, wait=True)


def stop_motors():
    """[A2] Stop all drivetrain motors immediately with active braking."""
    drivetrain.stop(BRAKE)


# ============================================================================ #
# GROUP A — A3: AUTONOMOUS NAVIGATION & EVENT TRIGGERS
# ============================================================================ #
def drive_safely_to_distance(target_mm, speed=DEFAULT_SPEED):
    """[A3] Advance in increments while continuously polling for obstacles."""
    step_mm = 100
    traveled = 0

    while traveled < target_mm:
        if is_obstacle_ahead():
            avoid_obstacle()
        else:
            remaining = target_mm - traveled
            chunk = step_mm if remaining > step_mm else remaining
            move_forward(chunk, speed)
            traveled += chunk
        wait(20, MSEC)

    stop_motors()


def navigate_to_pickup():
    """[A3] Navigate to pickup zone and trigger Group B via event."""
    global manipulation_done
    display_status("A3: Navigating", "To Pickup Zone")
    drive_safely_to_distance(PICKUP_DISTANCE_MM, DEFAULT_SPEED)

    display_status("A3: At Pickup", "Triggering Group B")
    manipulation_done = False
    pickup_zone_event.broadcast()

    while not manipulation_done:
        wait(20, MSEC)


def navigate_to_drop():
    """[A3] Transport object to drop zone and trigger Group B via event."""
    global manipulation_done
    display_status("A3: Transporting", "To Drop Zone")
    drive_safely_to_distance(DROP_DISTANCE_MM, DEFAULT_SPEED)

    display_status("A3: At Drop Zone", "Triggering Group B")
    manipulation_done = False
    drop_zone_event.broadcast()

    while not manipulation_done:
        wait(20, MSEC)


def return_to_start():
    """[A3] Back away from drop zone, turn around, and return to start."""
    display_status("A3: Returning", "To Start Zone")
    move_reverse(200, DEFAULT_SPEED)
    turn_right(180)
    drive_safely_to_distance(PICKUP_DISTANCE_MM + DROP_DISTANCE_MM, DEFAULT_SPEED)
    stop_motors()
    display_status("Mission Complete", "")


# ============================================================================ #
# GROUP B — B1: ARM & CLAW CALIBRATION, LIMITS, AND PICK-UP SEQUENCE
# ============================================================================ #
def clamp_angle(target_deg, min_deg, max_deg):
    """
    [B1] Enforce software angle limits to prevent mechanical overextension.

    Args:
        target_deg (float): Desired target angle in degrees.
        min_deg (float): Minimum safe angle limit in degrees.
        max_deg (float): Maximum safe angle limit in degrees.

    Returns:
        float: Clamped angle guaranteed to stay within [min_deg, max_deg].
    """
    if target_deg < min_deg:
        return min_deg
    if target_deg > max_deg:
        return max_deg
    return target_deg


def arm_angle_to_motor_deg(arm_deg):
    """
    [B1] Convert desired arm angle into motor encoder degrees using
    ARM_GEAR_RATIO after clamping within safe limits [ARM_MIN_DEG, ARM_MAX_DEG].

    Args:
        arm_deg (float): Desired output angle of the arm (degrees).

    Returns:
        float: Equivalent motor shaft angle (degrees).
    """
    safe_arm_deg = clamp_angle(arm_deg, ARM_MIN_DEG, ARM_MAX_DEG)
    return safe_arm_deg * ARM_GEAR_RATIO


def claw_angle_to_motor_deg(claw_deg):
    """
    [B1] Convert desired claw angle into motor encoder degrees using
    CLAW_GEAR_RATIO after clamping within [CLAW_MIN_DEG, CLAW_MAX_DEG].

    Args:
        claw_deg (float): Desired claw angle (degrees).

    Returns:
        float: Equivalent claw motor shaft angle (degrees).
    """
    safe_claw_deg = clamp_angle(claw_deg, CLAW_MIN_DEG, CLAW_MAX_DEG)
    return safe_claw_deg * CLAW_GEAR_RATIO


def calibrate_arm_and_claw():
    """
    [B1] Calibrate arm and claw motor zero positions, configure torque limits,
    enable HOLD braking to prevent sagging under load, and set motor timeouts
    so gripping a solid object never stalls the program indefinitely.
    """
    display_status("B1: Calibrating", "Arm & Claw...")

    # Reset encoder zero positions (robot starts with arm lowered & claw open)
    arm_motor.set_position(0, DEGREES)
    claw_motor.set_position(0, DEGREES)

    # Set torque limits to protect gears and avoid crushing the object
    arm_motor.set_max_torque(ARM_TORQUE_LIMIT, PERCENT)
    claw_motor.set_max_torque(CLAW_TORQUE_LIMIT, PERCENT)

    # HOLD keeps the arm lifted and claw firmly closed during transport
    arm_motor.set_stopping(HOLD)
    claw_motor.set_stopping(HOLD)

    # Configure smooth, repeatable speeds
    arm_motor.set_velocity(ARM_SPEED_PCT, PERCENT)
    claw_motor.set_velocity(CLAW_SPEED_PCT, PERCENT)

    # Timeouts prevent infinite blocking if the claw grips before target angle
    arm_motor.set_timeout(3, SECONDS)
    claw_motor.set_timeout(2, SECONDS)

    display_status("B1: Calibration", "Arm/Claw Ready")
    wait(300, MSEC)


def verify_arm_claw_direction_and_torque():
    """
    [B1] Small built-in verification routine to test arm and claw motor
    directions and torque limits safely using a small test angle (+15 deg).
    Call this during lab calibration before running the full mission.
    """
    calibrate_arm_and_claw()

    # Verify arm direction (+15 deg should lift upward)
    display_status("B1: Test Arm", "Lifting +15 deg")
    arm_motor.spin_to_position(arm_angle_to_motor_deg(15), DEGREES, wait=True)
    wait(400, MSEC)
    arm_motor.spin_to_position(arm_angle_to_motor_deg(0), DEGREES, wait=True)

    # Verify claw direction (+15 deg should close inward)
    display_status("B1: Test Claw", "Closing +15 deg")
    claw_motor.spin_to_position(claw_angle_to_motor_deg(15), DEGREES, wait=True)
    wait(400, MSEC)
    claw_motor.spin_to_position(claw_angle_to_motor_deg(0), DEGREES, wait=True)

    display_status("B1: Verify Done", "Limits OK")


def lower_arm():
    """
    [B1] Lower the manipulator arm to ARM_DOWN_DEG using encoder feedback
    with gear ratio conversion and overextension clamping.
    """
    t0 = brain.timer.time(MSEC)
    target_motor_deg = arm_angle_to_motor_deg(ARM_DOWN_DEG)
    arm_motor.spin_to_position(target_motor_deg, DEGREES, wait=True)
    log_action("lower_arm", t0)


def close_claw():
    """
    [B1] Close the claw to CLAW_CLOSE_DEG using encoder feedback to grip
    the target object within configured torque and angle limits.
    """
    t0 = brain.timer.time(MSEC)
    target_motor_deg = claw_angle_to_motor_deg(CLAW_CLOSE_DEG)
    claw_motor.spin_to_position(target_motor_deg, DEGREES, wait=True)
    log_action("close_claw", t0)


def lift_arm():
    """
    [B1] Lift the manipulator arm to ARM_UP_DEG using encoder feedback while
    enforcing ARM_MAX_DEG to prevent mechanical overextension.
    """
    t0 = brain.timer.time(MSEC)
    target_motor_deg = arm_angle_to_motor_deg(ARM_UP_DEG)
    arm_motor.spin_to_position(target_motor_deg, DEGREES, wait=True)
    log_action("lift_arm", t0)


def pickup_sequence():
    """
    [B1] Execute the complete pick-up sequence:
    lower_arm() -> close_claw() -> lift_arm()
    with real-time EXP Brain screen feedback and encoder position verification.
    """
    display_status("Picking object", "Lowering arm...")
    lower_arm()

    display_status("Picking object", "Closing claw...")
    close_claw()
    wait(200, MSEC)  # Brief settling delay for secure grip before lifting

    display_status("Picking object", "Lifting arm...")
    lift_arm()

    # Display final encoder readings on screen for debugging and verification
    arm_pos = round(arm_motor.position(DEGREES) / ARM_GEAR_RATIO, 1)
    claw_pos = round(claw_motor.position(DEGREES) / CLAW_GEAR_RATIO, 1)
    display_status(
        "Object secured",
        "A:" + str(arm_pos) + " C:" + str(claw_pos)
    )


# ============================================================================ #
# GROUP B — B2: PLACEMENT ROUTINE, SAFETY/RETRY LOGIC & LOGGING
# ============================================================================ #
def open_claw():
    """[B2] Open the claw to CLAW_OPEN_DEG to release the object."""
    t0 = brain.timer.time(MSEC)
    target_motor_deg = claw_angle_to_motor_deg(CLAW_OPEN_DEG)
    claw_motor.spin_to_position(target_motor_deg, DEGREES, wait=True)
    log_action("open_claw", t0)


def placement_sequence():
    """[B2] Execute placement routine (lower -> open -> lift) at drop zone."""
    display_status("Placing object", "")
    lower_arm()
    wait(150, MSEC)
    open_claw()
    wait(200, MSEC)
    lift_arm()
    display_status("Object placed", "")


def is_object_secured():
    """[B2] Verify whether an object is gripped inside the claw."""
    claw_pos = claw_motor.position(DEGREES) / CLAW_GEAR_RATIO
    return claw_pos < (CLAW_CLOSE_DEG - 5)


def pickup_with_retry(max_retries=2):
    """[B2] Execute pickup_sequence() with retry logic if pickup fails."""
    for attempt in range(1, max_retries + 1):
        pickup_sequence()
        if is_object_secured():
            return True

        display_status("Retry pickup", "Attempt " + str(attempt + 1))
        open_claw()
        wait(300, MSEC)

    display_status("Pickup failed", "Check alignment")
    return False


def log_action(action_name, start_time_ms):
    """[B2] Record elapsed time (ms) and motor power (Watts) into mission_log."""
    elapsed_ms = brain.timer.time(MSEC) - start_time_ms
    arm_pwr = round(arm_motor.power(WATT), 2)
    claw_pwr = round(claw_motor.power(WATT), 2)
    entry = {
        "action": action_name,
        "time_ms": elapsed_ms,
        "arm_watt": arm_pwr,
        "claw_watt": claw_pwr
    }
    mission_log.append(entry)


def print_mission_log():
    """[B2] Print recorded manipulator metrics to the console."""
    print("=== MANIPULATOR PERFORMANCE LOG ===")
    for item in mission_log:
        print(item)


# ============================================================================ #
# GROUP B — B3: EVENT HANDLERS & FULL SYSTEM INTEGRATION
# ============================================================================ #
def on_pickup_zone_reached():
    """[B3] Handle Group A arrival event at pickup zone."""
    global manipulation_done
    pickup_with_retry(max_retries=2)
    manipulation_done = True


def on_drop_zone_reached():
    """[B3] Handle Group A arrival event at drop zone."""
    global manipulation_done
    placement_sequence()
    manipulation_done = True


pickup_zone_event(on_pickup_zone_reached)
drop_zone_event(on_drop_zone_reached)


def run_autonomous_mission():
    """
    [A3 + B3] Master routine integrating navigation and manipulation:
    Start -> Calibrate -> Navigate -> Pick -> Transport -> Place -> Return.
    """
    brain.timer.clear()
    display_status("CS1424 Mission", "Initializing...")

    calibrate_sensors()       # Group A (A1)
    calibrate_arm_and_claw()  # Group B (B1)

    navigate_to_pickup()      # Group A (A3) -> triggers Group B (B3/B1/B2)
    navigate_to_drop()        # Group A (A3) -> triggers Group B (B3/B2)
    return_to_start()         # Group A (A3)

    total_sec = round(brain.timer.time(SECONDS), 2)
    display_status("Mission Done!", "Time: " + str(total_sec) + " s")
    print("Total Mission Time (s):", total_sec)
    print_mission_log()


# ============================================================================ #
# PROGRAM ENTRY POINT
# ============================================================================ #
run_autonomous_mission()
