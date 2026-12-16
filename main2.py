# ---------------------------------------------------------------------------- #
# Course:      CS1424 Course Project Assignment
# Project:     Autonomous Pick-and-Place and Navigation Challenge (VEX EXP)
# Language:    VEXcode EXP Python
# Team Layout (Matches Technical Report Roles & Responsibilities):
#   Group A (Navigation & Sensing):
#     - A1: Sensor Calibration (Distance & Inertial sensors, obstacle detection)
#     - A2: Movement Functions (Forward, reverse, turning, stopping, accuracy)
#     - A3: Obstacle Avoidance & Navigation (Avoidance, pathing, triggers, UI)
#   Group B (Manipulation & Control):
#     - B1: Arm Motor Calibration (Zero pos, 5:1 gear ratio, limits, arm motion)
#     - B2: Claw Control & Pick-up (Claw calibration, open/close, pickup routine)
#     - B3: Placement & Safety Logic (Placement, retry, logging, integration)
# ---------------------------------------------------------------------------- #

from vex import *

# ============================================================================ #
# 0. HARDWARE CONFIGURATION
# Note: Only these port/dimension constants may need adjustment in the lab
#       if the physical VEX EXP robot uses different Smart Ports.
# ============================================================================ #
brain = Brain()
brain_inertial = Inertial()

# Drivetrain motors (Group A - A2)
left_drive = Motor(Ports.PORT1, False)
right_drive = Motor(Ports.PORT6, True)

# SmartDrive pairs both drive motors with the EXP built-in Inertial Sensor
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

# Distance sensor for obstacle detection (Group A - A1)
distance_sensor = Distance(Ports.PORT3)

# Manipulator motors: Arm on Port 4 (B1), Claw on Port 5 (B2)
arm_motor = Motor(Ports.PORT4, False)
claw_motor = Motor(Ports.PORT5, False)

# ============================================================================ #
# 1. TUNABLE CONSTANTS & CALIBRATION PARAMETERS
# ============================================================================ #
# --- Group A Parameters (Navigation & Sensing) ---
DEFAULT_SPEED = 40          # Default driving velocity (%)
TURN_SPEED = 30             # Default turning velocity (%)
OBSTACLE_THRESHOLD_MM = 200 # Stop & avoid threshold distance (mm)
AVOID_TURN_ANGLE = 45       # Initial avoidance turn angle (degrees)
AVOID_CLEARANCE_MM = 250    # Forward clearance distance past obstacle (mm)
NAV_STEP_MM = 100           # Incremental step size for continuous sensing (mm)
PICKUP_DISTANCE_MM = 1000   # Predefined course distance to pickup zone (mm)
DROP_DISTANCE_MM = 1000     # Predefined course distance to drop zone (mm)

# --- Group B Parameters: Arm Motor (B1) ---
# Standard VEX EXP arm uses a 5:1 external gear ratio (12T -> 60T)
ARM_GEAR_RATIO = 5.0        # Motor degrees per 1 arm output degree
ARM_MIN_DEG = 0             # Lower software safety limit / zero baseline (deg)
ARM_MAX_DEG = 65            # Upper software safety limit vs overextension (deg)
ARM_DOWN_DEG = 0            # Arm angle for pick-up & placement (deg)
ARM_UP_DEG = 45             # Arm angle for lifted transport (deg)
ARM_SPEED_PCT = 30          # Controlled arm speed (%)
ARM_TORQUE_LIMIT = 60       # Arm maximum torque limit (%)

# --- Group B Parameters: Claw Motor (B2) ---
CLAW_GEAR_RATIO = 1.0       # Direct-drive claw ratio
CLAW_MIN_DEG = 0            # Fully open lower limit (deg)
CLAW_MAX_DEG = 70           # Maximum closed upper limit (deg)
CLAW_OPEN_DEG = 0           # Claw angle when open (deg)
CLAW_CLOSE_DEG = 55         # Claw target angle when gripping object (deg)
CLAW_SPEED_PCT = 40         # Controlled claw speed (%)
CLAW_TORQUE_LIMIT = 40      # Claw max torque to avoid crushing object (%)

# --- Group B Parameters: Safety & Retry (B3) ---
OBJECT_GRIP_MARGIN_DEG = 5  # Margin below CLAW_CLOSE_DEG indicating object held
MAX_PICKUP_RETRIES = 2      # Maximum automatic pick-up retries on failure

# ============================================================================ #
# 2. SHARED EVENTS, SYNCHRONIZATION & PERFORMANCE LOGS
# ============================================================================ #
pickup_zone_event = Event()  # Broadcast by Group A (A3) at pickup zone
drop_zone_event = Event()    # Broadcast by Group A (A3) at drop zone

manipulation_done = False    # Synchronization flag between Group A and Group B
obstacles_avoided = 0        # Counter for final mission performance summary
mission_log = []             # Stores motor power (W) and movement times (ms)


# ============================================================================ #
# UTILITY: EXP BRAIN SCREEN DEBUGGING UI (Group A - A3)
# ============================================================================ #
def display_status(line1, line2="", line3=""):
    """
    [A3] Display up to three lines of live status feedback on the EXP Brain
    screen for real-time debugging and lab demonstration visibility.

    Args:
        line1 (str): Primary stage or status title (row 1).
        line2 (str): Optional secondary status detail (row 2).
        line3 (str): Optional sensor/encoder metrics (row 3).
    """
    brain.screen.clear_screen()
    brain.screen.set_cursor(1, 1)
    brain.screen.print(line1)
    if line2:
        brain.screen.set_cursor(2, 1)
        brain.screen.print(line2)
    if line3:
        brain.screen.set_cursor(3, 1)
        brain.screen.print(line3)


# ============================================================================ #
# GROUP A — A1: SENSOR CALIBRATION & OBSTACLE DETECTION
# ============================================================================ #
def read_filtered_distance_mm(samples=3):
    """
    [A1] Read the Distance Sensor multiple times and return the averaged value
    in millimeters to reduce single-frame optical noise.

    Args:
        samples (int): Number of consecutive readings to average.

    Returns:
        float: Averaged distance in mm, or 9999.0 if no object is detected.
    """
    total = 0.0
    valid = 0
    for _ in range(samples):
        if distance_sensor.is_object_detected():
            total += distance_sensor.object_distance(MM)
            valid += 1
        wait(15, MSEC)

    if valid == 0:
        return 9999.0
    return total / valid


def calibrate_sensors():
    """
    [A1] Calibrate the built-in VEX EXP Inertial Sensor (heading reference)
    and verify initial Distance Sensor readings (mm) and heading (degrees).
    """
    display_status("A1: Calibrating", "Inertial & Dist", "Keep robot still")
    brain_inertial.calibrate()
    while brain_inertial.is_calibrating():
        wait(50, MSEC)

    brain_inertial.set_heading(0, DEGREES)
    dist_mm = round(read_filtered_distance_mm(3), 1)
    heading_deg = round(brain_inertial.heading(DEGREES), 1)

    display_status(
        "A1: Sensors OK",
        "Dist: " + str(dist_mm) + " mm",
        "Head: " + str(heading_deg) + " deg"
    )
    print("Calibration -> Distance(mm):", dist_mm, "| Heading(deg):", heading_deg)
    wait(800, MSEC)


def is_obstacle_ahead():
    """
    [A1] Determine whether an obstacle lies within OBSTACLE_THRESHOLD_MM (200 mm).

    Returns:
        bool: True if an obstacle is closer than 200 mm, False otherwise.
    """
    dist_mm = read_filtered_distance_mm(2)
    return dist_mm < OBSTACLE_THRESHOLD_MM


def test_sensor_accuracy(lighting_label, expected_mm):
    """
    [A1] Helper test routine for documenting distance sensor accuracy under
    different lighting conditions (bright, normal, dim) during lab checks.

    Args:
        lighting_label (str): Lighting condition label (e.g., "Normal Room").
        expected_mm (float): Ground-truth tape-measured distance (mm).
    """
    measured = round(read_filtered_distance_mm(5), 1)
    error = round(measured - expected_mm, 1)
    print("Lighting:", lighting_label, "| Expected:", expected_mm,
          "| Measured:", measured, "| Error(mm):", error)
    display_status("A1 Sensor Test", lighting_label, "Err: " + str(error) + " mm")


# ============================================================================ #
# GROUP A — A2: BASIC MOVEMENT FUNCTIONS & MOTION ACCURACY
# ============================================================================ #
def move_forward(distance, speed=DEFAULT_SPEED):
    """
    [A2] Drive the robot forward a specified distance at a given speed.

    Args:
        distance (float): Travel distance in millimeters (mm).
        speed (int): Drive velocity percentage (0-100%).
    """
    drivetrain.set_drive_velocity(speed, PERCENT)
    drivetrain.drive_for(FORWARD, distance, MM, wait=True)


def move_reverse(distance, speed=DEFAULT_SPEED):
    """
    [A2] Drive the robot in reverse a specified distance at a given speed.

    Args:
        distance (float): Travel distance in millimeters (mm).
        speed (int): Drive velocity percentage (0-100%).
    """
    drivetrain.set_drive_velocity(speed, PERCENT)
    drivetrain.drive_for(REVERSE, distance, MM, wait=True)


def turn_left(angle, speed=TURN_SPEED):
    """
    [A2] Turn the robot counterclockwise (left) by a specified angle using
    SmartDrive inertial heading control.

    Args:
        angle (float): Target turn angle in degrees.
        speed (int): Turn velocity percentage (0-100%).
    """
    drivetrain.set_turn_velocity(speed, PERCENT)
    drivetrain.turn_for(LEFT, angle, DEGREES, wait=True)


def turn_right(angle, speed=TURN_SPEED):
    """
    [A2] Turn the robot clockwise (right) by a specified angle using
    SmartDrive inertial heading control.

    Args:
        angle (float): Target turn angle in degrees.
        speed (int): Turn velocity percentage (0-100%).
    """
    drivetrain.set_turn_velocity(speed, PERCENT)
    drivetrain.turn_for(RIGHT, angle, DEGREES, wait=True)


def stop_motors():
    """
    [A2] Stop all drivetrain motors immediately using active BRAKE mode
    to prevent coasting overshoot.
    """
    drivetrain.stop(BRAKE)


def test_motion_accuracy():
    """
    [A2] Standalone test script to validate forward distance accuracy (500 mm)
    and turning accuracy (45 deg right, 45 deg left) against Inertial heading.
    """
    display_status("A2: Motion Test", "Forward 500 mm")
    move_forward(500, DEFAULT_SPEED)
    wait(500, MSEC)

    display_status("A2: Motion Test", "Turn Right 45")
    turn_right(45, TURN_SPEED)
    h1 = round(brain_inertial.heading(DEGREES), 1)
    print("After turn_right(45) -> Heading:", h1)
    wait(500, MSEC)

    display_status("A2: Motion Test", "Turn Left 45")
    turn_left(45, TURN_SPEED)
    h2 = round(brain_inertial.heading(DEGREES), 1)
    print("After turn_left(45) -> Heading:", h2)
    stop_motors()


# ============================================================================ #
# GROUP A — A3: OBSTACLE AVOIDANCE & AUTONOMOUS NAVIGATION
# ============================================================================ #
def avoid_obstacle():
    """
    [A3] Smooth obstacle avoidance maneuver triggered when distance < 200 mm:
    1) Stop immediately.
    2) Turn right by AVOID_TURN_ANGLE (45 deg); if still blocked, try left.
    3) Drive past the obstacle by AVOID_CLEARANCE_MM.
    4) Realign back to the original travel direction.
    """
    global obstacles_avoided
    obstacles_avoided += 1

    display_status("A3: Obstacle!", "Stopping...", "Count: " + str(obstacles_avoided))
    stop_motors()
    wait(200, MSEC)

    # Attempt right avoidance first; fall back to left if right is also blocked
    turn_right(AVOID_TURN_ANGLE, TURN_SPEED)
    if is_obstacle_ahead():
        display_status("A3: Right Blocked", "Trying Left...")
        turn_left(AVOID_TURN_ANGLE * 2, TURN_SPEED)
        move_forward(AVOID_CLEARANCE_MM, DEFAULT_SPEED)
        turn_right(AVOID_TURN_ANGLE, TURN_SPEED)
    else:
        move_forward(AVOID_CLEARANCE_MM, DEFAULT_SPEED)
        turn_left(AVOID_TURN_ANGLE, TURN_SPEED)

    display_status("A3: Path Clear", "Resuming course")


def drive_safely_to_distance(target_mm, speed=DEFAULT_SPEED):
    """
    [A3] Travel toward target_mm in small NAV_STEP_MM increments so the
    distance sensor continuously polls for obstacles between steps.

    Args:
        target_mm (float): Total forward distance to cover (mm).
        speed (int): Drive velocity percentage (0-100%).
    """
    traveled = 0
    while traveled < target_mm:
        if is_obstacle_ahead():
            avoid_obstacle()
        else:
            remaining = target_mm - traveled
            chunk = NAV_STEP_MM if remaining > NAV_STEP_MM else remaining
            move_forward(chunk, speed)
            traveled += chunk
        wait(20, MSEC)

    stop_motors()


def navigate_to_pickup():
    """
    [A3] Navigate autonomously from start zone to pickup zone while avoiding
    obstacles, broadcast pickup_zone_event to Group B, and wait for completion.
    """
    global manipulation_done
    display_status("A3: Navigating", "To Pickup Zone")
    drive_safely_to_distance(PICKUP_DISTANCE_MM, DEFAULT_SPEED)

    display_status("A3: At Pickup", "Triggering Group B")
    manipulation_done = False
    pickup_zone_event.broadcast()

    # Synchronize: pause navigation until Group B completes pick-up
    while not manipulation_done:
        wait(20, MSEC)


def navigate_to_drop():
    """
    [A3] Transport the secured object from pickup zone to drop zone while
    avoiding obstacles, broadcast drop_zone_event to Group B, and wait.
    """
    global manipulation_done
    display_status("A3: Transporting", "To Drop Zone")
    drive_safely_to_distance(DROP_DISTANCE_MM, DEFAULT_SPEED)

    display_status("A3: At Drop Zone", "Triggering Group B")
    manipulation_done = False
    drop_zone_event.broadcast()

    # Synchronize: wait until Group B finishes placement before backing away
    while not manipulation_done:
        wait(20, MSEC)


def return_to_start():
    """
    [A3] Back away safely from the placed object, turn 180 degrees, and
    navigate back to the starting zone.
    """
    display_status("A3: Returning", "To Start Zone")
    move_reverse(200, DEFAULT_SPEED)
    turn_right(180, TURN_SPEED)
    drive_safely_to_distance(PICKUP_DISTANCE_MM + DROP_DISTANCE_MM, DEFAULT_SPEED)
    stop_motors()
    display_status("A3: Returned", "At Start Zone")


# ============================================================================ #
# GROUP B — B1: ARM MOTOR CALIBRATION, LIMITS & POSITIONING
# ============================================================================ #
def clamp_angle(target_deg, min_deg, max_deg):
    """
    [B1] Enforce software angle bounds to prevent mechanical overextension.

    Args:
        target_deg (float): Desired target angle in degrees.
        min_deg (float): Minimum allowed safe angle (degrees).
        max_deg (float): Maximum allowed safe angle (degrees).

    Returns:
        float: Clamped angle strictly within [min_deg, max_deg].
    """
    if target_deg < min_deg:
        return min_deg
    if target_deg > max_deg:
        return max_deg
    return target_deg


def arm_angle_to_motor_deg(arm_deg):
    """
    [B1] Convert desired arm output angle into motor encoder degrees using
    ARM_GEAR_RATIO (5:1) after clamping within [ARM_MIN_DEG, ARM_MAX_DEG].

    Args:
        arm_deg (float): Desired arm angle in degrees.

    Returns:
        float: Equivalent arm motor shaft degrees.
    """
    safe_arm_deg = clamp_angle(arm_deg, ARM_MIN_DEG, ARM_MAX_DEG)
    return safe_arm_deg * ARM_GEAR_RATIO


def calibrate_arm_motor():
    """
    [B1] Calibrate the arm motor (Port 4) zero position, torque limit (60%),
    velocity (30%), HOLD stopping mode (prevents gravity sag), and 3 s timeout.
    """
    display_status("B1: Calibrating", "Arm Motor (P4)")
    arm_motor.set_position(0, DEGREES)
    arm_motor.set_max_torque(ARM_TORQUE_LIMIT, PERCENT)
    arm_motor.set_stopping(HOLD)
    arm_motor.set_velocity(ARM_SPEED_PCT, PERCENT)
    arm_motor.set_timeout(3, SECONDS)
    wait(200, MSEC)


def verify_arm_claw_direction_and_torque():
    """
    [B1] Small calibration test routine that gently lifts the arm by +15 deg
    to verify positive upward direction and safe torque/limit enforcement.
    """
    calibrate_arm_motor()
    display_status("B1: Verify Arm", "Lifting +15 deg")
    arm_motor.spin_to_position(arm_angle_to_motor_deg(15), DEGREES, wait=True)
    wait(400, MSEC)
    arm_motor.spin_to_position(arm_angle_to_motor_deg(0), DEGREES, wait=True)
    display_status("B1: Arm OK", "Limits Verified")


def lower_arm():
    """
    [B1] Lower the manipulator arm to ARM_DOWN_DEG (0 deg) using closed-loop
    encoder feedback with gear-ratio conversion and software clamping.
    """
    t0 = brain.timer.time(MSEC)
    target_motor_deg = arm_angle_to_motor_deg(ARM_DOWN_DEG)
    arm_motor.spin_to_position(target_motor_deg, DEGREES, wait=True)
    log_action("lower_arm", t0)


def lift_arm():
    """
    [B1] Lift the manipulator arm to ARM_UP_DEG (45 deg output / 225 deg motor)
    while enforcing ARM_MAX_DEG (65 deg) to prevent overextension.
    """
    t0 = brain.timer.time(MSEC)
    target_motor_deg = arm_angle_to_motor_deg(ARM_UP_DEG)
    arm_motor.spin_to_position(target_motor_deg, DEGREES, wait=True)
    log_action("lift_arm", t0)


# ============================================================================ #
# GROUP B — B2: CLAW CONTROL & PICK-UP SEQUENCE
# ============================================================================ #
def claw_angle_to_motor_deg(claw_deg):
    """
    [B2] Convert desired claw angle into motor encoder degrees using
    CLAW_GEAR_RATIO after clamping within [CLAW_MIN_DEG, CLAW_MAX_DEG].

    Args:
        claw_deg (float): Desired claw angle in degrees.

    Returns:
        float: Equivalent claw motor shaft degrees.
    """
    safe_claw_deg = clamp_angle(claw_deg, CLAW_MIN_DEG, CLAW_MAX_DEG)
    return safe_claw_deg * CLAW_GEAR_RATIO


def calibrate_claw_motor():
    """
    [B2] Calibrate the claw motor (Port 5) zero position (fully open), apply
    40% torque cap to avoid crushing the object, enable HOLD mode, and set a
    2-second timeout so gripping a solid object never deadlocks the program.
    """
    display_status("B2: Calibrating", "Claw Motor (P5)")
    claw_motor.set_position(0, DEGREES)
    claw_motor.set_max_torque(CLAW_TORQUE_LIMIT, PERCENT)
    claw_motor.set_stopping(HOLD)
    claw_motor.set_velocity(CLAW_SPEED_PCT, PERCENT)
    claw_motor.set_timeout(2, SECONDS)
    wait(200, MSEC)


def open_claw():
    """
    [B2] Open the claw to CLAW_OPEN_DEG (0 deg) using encoder feedback.
    """
    t0 = brain.timer.time(MSEC)
    target_motor_deg = claw_angle_to_motor_deg(CLAW_OPEN_DEG)
    claw_motor.spin_to_position(target_motor_deg, DEGREES, wait=True)
    log_action("open_claw", t0)


def close_claw():
    """
    [B2] Close the claw to CLAW_CLOSE_DEG (55 deg) to grip the target object
    under torque and timeout protection.
    """
    t0 = brain.timer.time(MSEC)
    target_motor_deg = claw_angle_to_motor_deg(CLAW_CLOSE_DEG)
    claw_motor.spin_to_position(target_motor_deg, DEGREES, wait=True)
    log_action("close_claw", t0)


def pickup_sequence():
    """
    [B2] Execute the complete object pick-up sequence using B1 & B2 primitives:
    lower_arm() -> close_claw() -> lift_arm()
    with real-time EXP Brain screen status and encoder position display.
    """
    display_status("Picking object", "Lowering arm...")
    lower_arm()

    display_status("Picking object", "Closing claw...")
    close_claw()
    wait(200, MSEC)  # Allow grip pressure to stabilize before lifting

    display_status("Picking object", "Lifting arm...")
    lift_arm()

    arm_pos = round(arm_motor.position(DEGREES) / ARM_GEAR_RATIO, 1)
    claw_pos = round(claw_motor.position(DEGREES) / CLAW_GEAR_RATIO, 1)
    display_status(
        "Object secured",
        "Arm: " + str(arm_pos) + " deg",
        "Claw: " + str(claw_pos) + " deg"
    )


# ============================================================================ #
# GROUP B — B3: PLACEMENT, SAFETY CHECKS, RETRY LOGIC, LOGGING & INTEGRATION
# ============================================================================ #
def placement_sequence():
    """
    [B3] Execute the object placement sequence at the drop zone:
    lower_arm() -> open_claw() -> lift_arm()
    with brief settling pauses to minimize drop error.
    """
    display_status("Placing object", "Lowering arm...")
    lower_arm()
    wait(150, MSEC)  # Let object rest gently on surface before releasing

    display_status("Placing object", "Opening claw...")
    open_claw()
    wait(200, MSEC)  # Ensure clean release before lifting

    display_status("Placing object", "Lifting arm...")
    lift_arm()
    display_status("Object placed", "Drop complete")


def is_object_secured():
    """
    [B3] Safety verification using claw encoder feedback: if the claw closes
    all the way to CLAW_CLOSE_DEG with no physical resistance, no object is
    present inside the claw.

    Returns:
        bool: True if an object is detected between the claws, False otherwise.
    """
    claw_pos = claw_motor.position(DEGREES) / CLAW_GEAR_RATIO
    return claw_pos < (CLAW_CLOSE_DEG - OBJECT_GRIP_MARGIN_DEG)


def pickup_with_retry(max_retries=MAX_PICKUP_RETRIES):
    """
    [B3] Execute pickup_sequence() with automatic retry safety logic if the
    object was not detected or dropped early.

    Args:
        max_retries (int): Maximum number of pick-up attempts.

    Returns:
        bool: True if object is securely gripped, False if all retries fail.
    """
    for attempt in range(1, max_retries + 1):
        pickup_sequence()
        if is_object_secured():
            return True

        display_status("B3: Retry Pickup", "Attempt " + str(attempt + 1))
        lower_arm()
        open_claw()
        wait(300, MSEC)

    display_status("B3: Pickup Failed", "Check alignment")
    return False


def log_action(action_name, start_time_ms):
    """
    [B3] Record elapsed movement time (ms) and motor power draw (Watts) for
    every manipulator action into mission_log for report analysis.

    Args:
        action_name (str): Name of the executed action.
        start_time_ms (float): Brain timer reading before the action started.
    """
    elapsed_ms = round(brain.timer.time(MSEC) - start_time_ms, 1)
    arm_pwr = round(arm_motor.power(WATT), 2)
    claw_pwr = round(claw_motor.power(WATT), 2)
    mission_log.append({
        "action": action_name,
        "time_ms": elapsed_ms,
        "arm_watt": arm_pwr,
        "claw_watt": claw_pwr
    })


def print_mission_log():
    """
    [B3] Output the complete manipulator performance log to the console.
    """
    print("=== MANIPULATOR PERFORMANCE LOG ===")
    for entry in mission_log:
        print(entry)


def on_pickup_zone_reached():
    """
    [B3] Event callback triggered by Group A upon arriving at the pickup zone.
    Runs pick-up with retry logic and signals completion via manipulation_done.
    """
    global manipulation_done
    pickup_with_retry(MAX_PICKUP_RETRIES)
    manipulation_done = True


def on_drop_zone_reached():
    """
    [B3] Event callback triggered by Group A upon arriving at the drop zone.
    Executes placement sequence and signals completion via manipulation_done.
    """
    global manipulation_done
    placement_sequence()
    manipulation_done = True


# Register Group B callbacks to Group A navigation events
pickup_zone_event(on_pickup_zone_reached)
drop_zone_event(on_drop_zone_reached)


def run_autonomous_mission():
    """
    [A3 + B3] Master integrated autonomous routine:
    Start -> Calibrate -> Navigate -> Pick -> Transport -> Place -> Return.
    """
    brain.timer.clear()
    display_status("CS1424 Mission", "Initializing...")

    # Phase 1: Full system calibration (A1, B1, B2)
    calibrate_sensors()       # A1
    calibrate_arm_motor()     # B1
    calibrate_claw_motor()    # B2

    # Phase 2: Navigate to pickup zone and pick up object (A3 -> B3/B2/B1)
    navigate_to_pickup()

    # Phase 3: Transport to drop zone and place object (A3 -> B3/B2/B1)
    navigate_to_drop()

    # Phase 4: Return to starting zone (A3)
    return_to_start()

    # Phase 5: Display & print final mission performance summary
    total_sec = round(brain.timer.time(SECONDS), 2)
    display_status(
        "Mission Done!",
        "Time: " + str(total_sec) + " s",
        "Avoided: " + str(obstacles_avoided)
    )
    print("Total Mission Time (s):", total_sec)
    print("Obstacles Avoided:", obstacles_avoided)
    print_mission_log()


# ============================================================================ #
# PROGRAM ENTRY POINT
# ============================================================================ #
run_autonomous_mission()
