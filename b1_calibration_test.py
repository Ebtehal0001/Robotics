# ---------------------------------------------------------------------------- #
# CS1424 Project — Subgroup B (Student B1)
# File:        b1_calibration_test.py
# Purpose:     Standalone lab test script to:
#              1) Read exact arm & claw encoder angles by hand (COAST mode)
#              2) Verify motor directions and safe torque limits
#              3) Test the complete pick-up sequence with Brain screen feedback
#
# How to use in the lab:
#   Change TEST_MODE below to 1, 2, or 3, download to the VEX EXP Brain,
#   and run. Record all measured values for main.py and the technical report.
# ---------------------------------------------------------------------------- #

from vex import *

brain = Brain()

# ============================================================================ #
# STEP 0: SET YOUR ROBOT'S ACTUAL PORTS & DIRECTION FLAGS HERE
# Check which Smart Ports (PORT1 - PORT10) the arm and claw are plugged into.
# Flip False <-> True if positive degrees move in the opposite direction.
# ============================================================================ #
arm_motor = Motor(Ports.PORT4, False)
claw_motor = Motor(Ports.PORT5, False)

# Select which test to run:
#   1 = Live Encoder Reader (move arm & claw by hand to find exact degrees)
#   2 = Direction & Torque Limit Verification (gentle +20 deg test)
#   3 = Full Pick-up Sequence Test (lower -> close -> lift)
TEST_MODE = 1

# ============================================================================ #
# CALIBRATION VALUES (Update these after running TEST_MODE = 1 and 2)
# ============================================================================ #
ARM_DOWN_DEG = 0         # Arm resting / pickup height (degrees)
ARM_UP_DEG = 90          # Arm lifted carry height (degrees)
ARM_MAX_DEG = 110        # Hard software limit to prevent overextension (degrees)
CLAW_OPEN_DEG = 0        # Claw fully open (degrees)
CLAW_CLOSE_DEG = 60      # Claw closed around target object (degrees)

ARM_SPEED_PCT = 30       # Safe arm velocity (%)
CLAW_SPEED_PCT = 40      # Safe claw velocity (%)
ARM_TORQUE_PCT = 60      # Safe torque limit for arm (%)
CLAW_TORQUE_PCT = 40     # Safe torque limit for claw (%)


def show_screen(line1, line2="", line3=""):
    """Helper to display clear debug info on the VEX EXP Brain screen."""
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
# TEST 1: LIVE ENCODER ANGLE READER (ZERO POSITION & LIMIT FINDER)
# Start with the arm fully lowered and claw fully open before pressing Run.
# Then gently move the arm and claw by hand and write down the numbers!
# ============================================================================ #
def run_encoder_reader():
    arm_motor.set_position(0, DEGREES)
    claw_motor.set_position(0, DEGREES)

    # Set COAST mode so you can move the arm & claw freely by hand
    arm_motor.stop(COAST)
    claw_motor.stop(COAST)

    while True:
        arm_deg = round(arm_motor.position(DEGREES), 1)
        claw_deg = round(claw_motor.position(DEGREES), 1)
        show_screen(
            "B1 Angle Finder",
            "Arm:  " + str(arm_deg) + " deg",
            "Claw: " + str(claw_deg) + " deg"
        )
        wait(150, MSEC)


# ============================================================================ #
# TEST 2: DIRECTION & TORQUE LIMIT VERIFICATION
# Gently nudges each motor +20 degrees at low speed/torque so nothing breaks.
# Verify:
#   - Positive arm degrees should LIFT the arm UP
#   - Positive claw degrees should CLOSE the claw
# If either moves backward, change False -> True in Motor(...) above!
# ============================================================================ #
def run_direction_and_torque_test():
    arm_motor.set_position(0, DEGREES)
    claw_motor.set_position(0, DEGREES)

    arm_motor.set_max_torque(ARM_TORQUE_PCT, PERCENT)
    claw_motor.set_max_torque(CLAW_TORQUE_PCT, PERCENT)
    arm_motor.set_velocity(20, PERCENT)
    claw_motor.set_velocity(20, PERCENT)
    arm_motor.set_timeout(2, SECONDS)
    claw_motor.set_timeout(2, SECONDS)

    # Test 2A: Arm direction (+20 deg should lift UP)
    show_screen("Testing Arm +20", "Should lift UP")
    arm_motor.spin_to_position(20, DEGREES, wait=True)
    wait(1000, MSEC)
    arm_motor.spin_to_position(0, DEGREES, wait=True)
    wait(500, MSEC)

    # Test 2B: Claw direction (+20 deg should CLOSE)
    show_screen("Testing Claw +20", "Should CLOSE")
    claw_motor.spin_to_position(20, DEGREES, wait=True)
    wait(1000, MSEC)
    claw_motor.spin_to_position(0, DEGREES, wait=True)

    show_screen("Direction Test", "Completed!")


# ============================================================================ #
# TEST 3: STANDALONE PICK-UP SEQUENCE (B1 CORE DELIVERABLE)
# Place the target object right in front of the open claw before running.
# ============================================================================ #
def calibrate_arm_and_claw():
    show_screen("B1: Calibrating", "Arm & Claw...")
    arm_motor.set_position(0, DEGREES)
    claw_motor.set_position(0, DEGREES)

    arm_motor.set_max_torque(ARM_TORQUE_PCT, PERCENT)
    claw_motor.set_max_torque(CLAW_TORQUE_PCT, PERCENT)

    # HOLD prevents the arm from sagging under object weight
    arm_motor.set_stopping(HOLD)
    claw_motor.set_stopping(HOLD)

    arm_motor.set_velocity(ARM_SPEED_PCT, PERCENT)
    claw_motor.set_velocity(CLAW_SPEED_PCT, PERCENT)

    # Timeouts prevent stalling if claw grips the object before target degrees
    arm_motor.set_timeout(3, SECONDS)
    claw_motor.set_timeout(2, SECONDS)
    wait(300, MSEC)


def lower_arm():
    arm_motor.spin_to_position(ARM_DOWN_DEG, DEGREES, wait=True)


def close_claw():
    claw_motor.spin_to_position(CLAW_CLOSE_DEG, DEGREES, wait=True)


def lift_arm():
    # Software limit prevents mechanical overextension
    safe_target = ARM_UP_DEG if ARM_UP_DEG <= ARM_MAX_DEG else ARM_MAX_DEG
    arm_motor.spin_to_position(safe_target, DEGREES, wait=True)


def test_pickup_sequence():
    calibrate_arm_and_claw()

    show_screen("Picking object", "Lowering arm...")
    lower_arm()

    show_screen("Picking object", "Closing claw...")
    close_claw()
    wait(300, MSEC)

    show_screen("Picking object", "Lifting arm...")
    lift_arm()

    arm_pos = round(arm_motor.position(DEGREES), 1)
    claw_pos = round(claw_motor.position(DEGREES), 1)
    show_screen(
        "Object secured",
        "Arm: " + str(arm_pos) + " deg",
        "Claw: " + str(claw_pos) + " deg"
    )
    print("Pickup Done -> Arm:", arm_pos, "deg | Claw:", claw_pos, "deg")


# ============================================================================ #
# RUN SELECTED TEST MODE
# ============================================================================ #
if TEST_MODE == 1:
    run_encoder_reader()
elif TEST_MODE == 2:
    run_direction_and_torque_test()
elif TEST_MODE == 3:
    test_pickup_sequence()
