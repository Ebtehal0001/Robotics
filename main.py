# ---------------------------------------------------------------------------- #  hgygyuهنا كتبت
# CS1424 Course Project: Autonomous Pick-and-Place & Navigation (VEX EXP)
# Language: VEXcode EXP Python
# Team Structure: Group A (A1, A2, A3) + Group B (B1, B2, B3) halimah alasmari 
# ---------------------------------------------------------------------------- #

from vex import *

# ============================================================================ #
# 0. HARDWARE CONFIGURATION (تعديل المنافذ حسب تركيب الروبوت في المعمل)
# ============================================================================ #
brain = Brain()
brain_inertial = Inertial()

# Drive motors (Group A)
left_drive = Motor(Ports.PORT1, False)
right_drive = Motor(Ports.PORT6, True)

# SmartDrive: عدّل wheelTravel و trackWidth حسب مقاسات الروبوت في المعمل (mm)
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

# Sensors (Group A - A1)
distance_sensor = Distance(Ports.PORT3)

# Manipulator motors (Group B - B1)
arm_motor = Motor(Ports.PORT4, False)
claw_motor = Motor(Ports.PORT5, False)

# ============================================================================ #
# SHARED CONSTANTS & PARAMETERS (يتم ضبطها أثناء المعايرة في المعمل)
# ============================================================================ #
# Group A parameters
DEFAULT_SPEED = 40          # %
OBSTACLE_THRESHOLD_MM = 200 # mm
AVOID_TURN_ANGLE = 45       # degrees
PICKUP_DISTANCE_MM = 1000   # المسافة التقريبية لمنطقة الالتقاط (mm)
DROP_DISTANCE_MM = 1000     # المسافة التقريبية لمنطقة التوصيل (mm)

# Group B parameters (زوايا المحرك بالدرجات بعد المعايرة)
ARM_DOWN_DEG = 0
ARM_UP_DEG = 90
ARM_MAX_DEG = 110           # حد أقصى لمنع التمدد الزائد (overextension)
CLAW_OPEN_DEG = 0
CLAW_CLOSE_DEG = 60
ARM_TORQUE_LIMIT = 60       # %
CLAW_TORQUE_LIMIT = 40      # %

# ============================================================================ #
# SHARED EVENTS & SYNC STATE (نقطة الربط المتفق عليها بين A3 و B3)
# ============================================================================ #
pickup_zone_event = Event()
drop_zone_event = Event()

manipulation_done = False
mission_log = []  # سجل طاقة المحركات وأوقات الحركة (B2)


# ============================================================================ #
# UTILITY: BRAIN SCREEN STATUS (مسؤولية A3)
# ============================================================================ #
def display_status(line1, line2=""):
    """عرض حالة الروبوت على شاشة EXP Brain لتتبع التنفيذ والأخطاء."""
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
    """
    [A1] معايرة حساس المسافة والحساس الداخلي (Inertial).
    يطبع القراءة الابتدائية بالملم والزاوية بالدرجات للتأكد من الدقة.
    """
    display_status("A1: Calibrating...", "Keep robot still")
    brain_inertial.calibrate()
    while brain_inertial.is_calibrating():
        wait(50, MSEC)

    dist_mm = distance_sensor.object_distance(MM)
    heading_deg = brain_inertial.heading(DEGREES)
    display_status("Dist: " + str(round(dist_mm, 1)) + " mm",
                   "Head: " + str(round(heading_deg, 1)) + " deg")
    wait(1000, MSEC)


def is_obstacle_ahead():
    """[A1] يتحقق هل يوجد عائق أقرب من الحد المسموح (200 mm)."""
    if distance_sensor.is_object_detected():
        return distance_sensor.object_distance(MM) < OBSTACLE_THRESHOLD_MM
    return False


def avoid_obstacle():
    """
    [A1] خوارزمية تفادي العائق.
    عدّل القيم (الزاوية والمسافة) في المعمل حتى تكون الحركة سلسة.
    """
    display_status("A1: Obstacle!", "Avoiding...")
    stop_motors()
    wait(200, MSEC)

    turn_right(AVOID_TURN_ANGLE)
    move_forward(250, DEFAULT_SPEED)  # تجاوز العائق
    turn_left(AVOID_TURN_ANGLE)       # الرجوع لاتجاه المسار الأصلي
    display_status("A1: Path Clear", "Resuming...")


# ============================================================================ #
# GROUP A — A2: BASIC MOVEMENT FUNCTIONS
# ============================================================================ #
def move_forward(distance, speed=DEFAULT_SPEED):
    """[A2] تحريك الروبوت للأمام مسافة محددة (mm) بسرعة محددة (%)."""
    drivetrain.set_drive_velocity(speed, PERCENT)
    drivetrain.drive_for(FORWARD, distance, MM, wait=True)


def move_reverse(distance, speed=DEFAULT_SPEED):
    """[A2] تحريك الروبوت للخلف مسافة محددة (mm) بسرعة محددة (%)."""
    drivetrain.set_drive_velocity(speed, PERCENT)
    drivetrain.drive_for(REVERSE, distance, MM, wait=True)


def turn_left(angle, speed=30):
    """[A2] تدوير الروبوت لليسار بزاوية محددة (degrees)."""
    drivetrain.set_turn_velocity(speed, PERCENT)
    drivetrain.turn_for(LEFT, angle, DEGREES, wait=True)


def turn_right(angle, speed=30):
    """[A2] تدوير الروبوت لليمين بزاوية محددة (degrees)."""
    drivetrain.set_turn_velocity(speed, PERCENT)
    drivetrain.turn_for(RIGHT, angle, DEGREES, wait=True)


def stop_motors():
    """[A2] إيقاف جميع محركات الحركة فوراً."""
    drivetrain.stop(BRAKE)


# ============================================================================ #
# GROUP A — A3: AUTONOMOUS NAVIGATION & TRIGGERS
# ============================================================================ #
def drive_safely_to_distance(target_mm, speed=DEFAULT_SPEED):
    """
    [A3] المشي لمسافة محددة مع فحص مستمر للعوائق كل 20ms
    (لأن drive_for العادية تمنع قراءة الحساس أثناء المشي).
    """
    step_mm = 100  # يمشي على خطوات صغيرة أو يتابع الـ encoder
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
    """[A3] التنقل من نقطة البداية إلى منطقة الالتقاط ثم إرسال إشارة لـ Group B."""
    global manipulation_done
    display_status("A3: Navigating", "To Pickup Zone")
    drive_safely_to_distance(PICKUP_DISTANCE_MM, DEFAULT_SPEED)

    display_status("A3: Reached Pickup", "Triggering Group B")
    manipulation_done = False
    pickup_zone_event.broadcast()

    # انتظار انتهاء Group B من الالتقاط قبل التحرك
    while not manipulation_done:
        wait(20, MSEC)


def navigate_to_drop():
    """[A3] نقل الغرض من منطقة الالتقاط إلى منطقة التوصيل ثم إرسال إشارة لـ Group B."""
    global manipulation_done
    display_status("A3: Transporting", "To Drop Zone")
    drive_safely_to_distance(DROP_DISTANCE_MM, DEFAULT_SPEED)

    display_status("A3: Reached Drop", "Triggering Group B")
    manipulation_done = False
    drop_zone_event.broadcast()

    # انتظار انتهاء Group B من الوضع قبل الرجوع
    while not manipulation_done:
        wait(20, MSEC)


def return_to_start():
    """[A3] الرجوع بعد وضع الغرض."""
    display_status("A3: Returning", "To Start Zone")
    move_reverse(200, DEFAULT_SPEED)
    turn_right(180)
    drive_safely_to_distance(PICKUP_DISTANCE_MM + DROP_DISTANCE_MM, DEFAULT_SPEED)
    stop_motors()
    display_status("Mission Complete!", "")


# ============================================================================ #
# GROUP B — B1: ARM/CLAW CALIBRATION & PICK-UP SEQUENCE
# ============================================================================ #
def calibrate_arm_and_claw():
    """
    [B1] معايرة نقطة الصفر لمحركات الذراع والمخلب، وضبط العزم ووضع الثبات (HOLD).
    """
    display_status("B1: Calibrating", "Arm & Claw")
    arm_motor.set_position(0, DEGREES)
    claw_motor.set_position(0, DEGREES)

    arm_motor.set_max_torque(ARM_TORQUE_LIMIT, PERCENT)
    claw_motor.set_max_torque(CLAW_TORQUE_LIMIT, PERCENT)

    arm_motor.set_stopping(HOLD)
    claw_motor.set_stopping(HOLD)

    arm_motor.set_velocity(30, PERCENT)
    claw_motor.set_velocity(40, PERCENT)

    # مهم جداً: تحديد مهلة (Timeout) حتى لا يعلق الكود إذا اصطدم المخلب بالغرض قبل الزاوية المستهدفة
    arm_motor.set_timeout(3, SECONDS)
    claw_motor.set_timeout(2, SECONDS)
    wait(300, MSEC)


def lower_arm():
    """[B1] إنزال الذراع باستخدام قراءة الـ Encoder."""
    t0 = brain.timer.time(MSEC)
    arm_motor.spin_to_position(ARM_DOWN_DEG, DEGREES, wait=True)
    log_action("lower_arm", t0)


def close_claw():
    """[B1] إغلاق المخلب لإمساك الغرض."""
    t0 = brain.timer.time(MSEC)
    claw_motor.spin_to_position(CLAW_CLOSE_DEG, DEGREES, wait=True)
    log_action("close_claw", t0)


def lift_arm():
    """[B1] رفع الذراع مع فحص عدم تجاوز الحد الأقصى (overextension protection)."""
    t0 = brain.timer.time(MSEC)
    safe_target = ARM_UP_DEG if ARM_UP_DEG <= ARM_MAX_DEG else ARM_MAX_DEG
    arm_motor.spin_to_position(safe_target, DEGREES, wait=True)
    log_action("lift_arm", t0)


def pickup_sequence():
    """[B1] تسلسل الالتقاط الأساسي مع رسائل شاشة الروبوت."""
    display_status("B1: Picking object", "")
    lower_arm()
    close_claw()
    wait(200, MSEC)
    lift_arm()
    display_status("B1: Object secured", "")


# ============================================================================ #
# GROUP B — B2: PLACEMENT, SAFETY/RETRY & LOGGING
# ============================================================================ #
def open_claw():
    """[B2] فتح المخلب لوضع الغرض."""
    t0 = brain.timer.time(MSEC)
    claw_motor.spin_to_position(CLAW_OPEN_DEG, DEGREES, wait=True)
    log_action("open_claw", t0)


def placement_sequence():
    """[B2] تسلسل وضع الغرض في منطقة التوصيل بأقل خطأ ممكن."""
    display_status("B2: Placing object", "")
    lower_arm()
    wait(150, MSEC)
    open_claw()
    wait(200, MSEC)
    lift_arm()
    display_status("B2: Object placed", "")


def is_object_secured():
    """
    [B2] فحص أمان: التأكد أن الغرض ممسوك فعلاً.
    مثال: إذا أغلق المخلب بالكامل للزاوية القصوى بدون مقاومة، فغالباً لم يمسك شيئاً.
    عدّل الشرط حسب شكل الغرض وحجم المخلب في المعمل.
    """
    claw_pos = claw_motor.position(DEGREES)
    return claw_pos < (CLAW_CLOSE_DEG - 5)


def pickup_with_retry(max_retries=2):
    """[B2] تنفيذ الالتقاط مع إعادة المحاولة في حال الفشل."""
    for attempt in range(1, max_retries + 1):
        pickup_sequence()
        if is_object_secured():
            return True

        display_status("B2: Retry pickup", "Attempt " + str(attempt + 1))
        open_claw()
        wait(300, MSEC)

    display_status("B2: Pickup failed", "Check alignment")
    return False


def log_action(action_name, start_time_ms):
    """[B2] تسجيل وقت الحركة وطاقة المحركات في السجل للتقرير."""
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
    """[B2] طباعة السجل في الكونسول (Terminal) لنسخه في التقرير."""
    print("=== MISSION LOG ===")
    for item in mission_log:
        print(item)


# ============================================================================ #
# GROUP B — B3: EVENT HANDLERS & FULL INTEGRATION
# ============================================================================ #
def on_pickup_zone_reached():
    """[B3] استقبال إشارة الوصول لمنطقة الالتقاط من Group A."""
    global manipulation_done
    pickup_with_retry(max_retries=2)
    manipulation_done = True


def on_drop_zone_reached():
    """[B3] استقبال إشارة الوصول لمنطقة التوصيل من Group A."""
    global manipulation_done
    placement_sequence()
    manipulation_done = True


# ربط الأحداث بالدوال (Event Registration)
pickup_zone_event(on_pickup_zone_reached)
drop_zone_event(on_drop_zone_reached)


def run_autonomous_mission():
    """
    [A3 + B3] الدالة الرئيسية للمهمة الكاملة:
    Start -> Navigate -> Pick -> Transport -> Place -> Return
    """
    brain.timer.clear()
    display_status("CS1424 Mission", "Initializing...")

    # 1. Calibration
    calibrate_sensors()       # A1
    calibrate_arm_and_claw()  # B1

    # 2. Navigate & Pick
    navigate_to_pickup()      # A3 -> triggers B3/B1/B2

    # 3. Transport & Place
    navigate_to_drop()        # A3 -> triggers B3/B2

    # 4. Return
    return_to_start()         # A3

    # 5. Print total time & logs for testing report
    total_sec = round(brain.timer.time(SECONDS), 2)
    display_status("Done!", "Time: " + str(total_sec) + " s")
    print("Total Mission Time (s):", total_sec)
    print_mission_log()


# ============================================================================ #
# ENTRY POINT
# ============================================================================ #
run_autonomous_mission()
