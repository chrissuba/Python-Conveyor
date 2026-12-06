"""colour_sorter controller."""

import time
from random import uniform
from math import pi             # pi for rotation configuration (rad)
from datetime import datetime   # for timestamps
from enum import Enum           # for classification
from dataclasses import dataclass, field

from controller import Robot, Motor, DistanceSensor, PositionSensor, Camera

# ------------------- CONSTANTS ----------------------------

TIMEOUT_MAX: float = 20.0       # seconds til timeout
TIMESTEP_COUNTER = 8            # 256 ms per each number
OBSTRUCT_THRESH = .05           # mm
RESET_TIMEOUT = 120             # steps

# ------------------- CLASSES ----------------------------
## ------------------ DATACLASSES ------------------------

@dataclass
class MotorConfig:
    name: str = ""
    position_default: float = 0.0
    position_red: float = 0.0
    position_blue: float = 0.0
    position_unknown: float = 0.0
    velocity: float = 2.0
    motor: Motor = field(default_factory=Motor)


@dataclass
class SensorConfig:
    name: str = ""
    sensor_tol: float = 0.0
    sensor: DistanceSensor | PositionSensor = field(default_factory=PositionSensor)
    note: str = ""


@dataclass
class ArmConfig:
    arm_motors: list[MotorConfig] = field(default_factory=list)
    grip_motors: list[MotorConfig] = field(default_factory=list)
    all_sensors: list[SensorConfig] = field(default_factory=list)


## ------------------ ENUMS ------------------------------

class State(Enum):
    """arm state machine"""
    NONE = 0
    WAITING = 1
    CLASSIFY = 2
    PICK = 3
    TRANSFER = 4
    RELEASE = 5
    RETURN = 6
    ERROR = 7
    VERIFY = 9
    RESET = 8


class ErrorState(Enum):
    """Error states for failed states"""
    NONE = 0
    EMPTY_LINE = 1
    WRONG_SORT = 2
    UNKNOWN_COLOR = 3
    OBSTRUCTED = 4


class Color(Enum):
    """color identification enum"""
    NONE = 0
    RED = 1
    BLUE = 2
    UNKNOWN = 3  # MUHAMMAD: new value, an object with another colour (e.g. green)


class Grip(Enum):
    """Gripper States"""
    NONE = 0
    OPEN = 1
    CLOSED = 2


# ------------------- FUNCTIONS ----------------------------

def convert_to_color(_r: float, _g: float, _b: float) -> Color:
    """color identification"""
    R = int(_r*255)
    G = int(_g*255)
    B = int(_b*255)
    
    if R == 255 and B == 0 and G == 0:
        return Color.RED
    elif B == 255 and R == 0 and G == 0:
        return Color.BLUE
    else:
        return Color.UNKNOWN  # MUHAMMAD: was Color.NONE


def open_gripper() -> None:
    """open claw gripper, change state"""
    global grip_state
    for grip_motor in UR5E_CONFIGURATION.grip_motors:
        if grip_motor.motor.target_position <= .0495:
            continue
        grip_motor.motor.setPosition(grip_motor.motor.getMinPosition())
    grip_state = Grip.OPEN
    log("Gripper: open")


def close_gripper() -> None:
    """close claw gripper, change state"""
    global grip_state
    for grip_motor in UR5E_CONFIGURATION.grip_motors:
        grip_motor.motor.setPosition(grip_motor.motor.getMaxPosition())
    grip_state = Grip.CLOSED
    log("Gripper: closed")


def move_to_crate(color: Color, variable_amount: float = 0.0) -> None:
    """Move to specified crate"""
    match color:
        case Color.RED:
            for arm_motor in UR5E_CONFIGURATION.arm_motors:
                new_pos = uniform(arm_motor.position_red - variable_amount, arm_motor.position_red + variable_amount)
                arm_motor.motor.setPosition(new_pos)
        case Color.BLUE:
            for arm_motor in UR5E_CONFIGURATION.arm_motors:
                new_pos = uniform(arm_motor.position_blue - variable_amount, arm_motor.position_blue + variable_amount)
                arm_motor.motor.setPosition(new_pos)


def move_out_of_way() -> None:
    """Move arm away from unknown color object"""
    for arm_motor in UR5E_CONFIGURATION.arm_motors:
        arm_motor.motor.setPosition(arm_motor.position_unknown)


def log(info: str = "") -> None:
    """
    time stamp for printouts

    :param info: Takes in any string and assigns it as a text to print.
    :return: None
    """
    print(f"[{str(datetime.now()).split(' ')[1]}] {info}")


def detect_can_color() -> None:
    """detect can object and color"""
    global obj_id, colordetect
    robjects = camera.getRecognitionObjects()
    for robj in robjects:
        if robj.model != "can":
            continue
        obj_id = robj.getId()
        r,g,b = robj.getColors()[:3]
        colordetect = convert_to_color(r,g,b)


def detect_crate_color() -> Color:
    """detect crate object and color"""
    global camera
    robjects = camera.getRecognitionObjects()
    for robj in robjects:
        if robj.model != "crate":
            continue
        r,g,b = robj.getColors()[:3]
        return convert_to_color(r,g,b)


def is_obstructed(threshold: float = OBSTRUCT_THRESH) -> bool:
    """'target' is shoulder lift joint, 'actual' is shoulder lift joint SENSOR"""
    target = UR5E_CONFIGURATION.arm_motors[1].motor.getTargetPosition()
    actual = UR5E_CONFIGURATION.all_sensors[4].sensor.getValue()
    return abs(target - actual) > threshold


def print_counters() -> None:
    """print the current counts"""
    global red_count, blue_count, unknown_count, error_count
    log(f"COUNTERS red={red_count} blue={blue_count} unknown={unknown_count} errors={error_count}")


# create the Robot instance.
robot = Robot()

# ------------------- CONSTANTS CONT. ----------------------

TIMESTEP = int(robot.getBasicTimeStep())
UR5E_CONFIGURATION: ArmConfig = ArmConfig()

## ------------------ CONFIGURATIONS -----------------------
# Arm and gripper motor values for the different positions

UR5E_CONFIGURATION.arm_motors.append(
    MotorConfig(
        name="shoulder_pan_joint",
        motor=robot.getDevice("shoulder_pan_joint"),
        position_blue=0.5,
        )
    )

UR5E_CONFIGURATION.arm_motors.append(
    MotorConfig(
        name="shoulder_lift_joint",
        motor=robot.getDevice("shoulder_lift_joint"),
        position_red=-1.88,
        position_blue=-1.88,
        position_unknown=-pi/2,
        )
    )

UR5E_CONFIGURATION.arm_motors.append(
    MotorConfig(
        name="elbow_joint",
        motor=robot.getDevice("elbow_joint"),
        position_red=-2.14,
        position_blue=-2.14,
        position_unknown=0.0,
        )
    )

UR5E_CONFIGURATION.arm_motors.append(
    MotorConfig(
        name="wrist_1_joint",
        motor=robot.getDevice("wrist_1_joint"),
        position_red=-2.45,
        position_blue=-2.45,
        position_unknown=0.0,
        )
    )

UR5E_CONFIGURATION.arm_motors.append(
    MotorConfig(
        name="wrist_2_joint",
        motor=robot.getDevice("wrist_2_joint"),
        position_red=-1.51,
        position_blue=-1.51,
        position_unknown=0.0,
        )
    )

UR5E_CONFIGURATION.grip_motors.append(
    MotorConfig(
        name="finger_1_joint_1",
        motor=robot.getDevice("finger_1_joint_1"),
        position_red=0.85,
        position_blue=0.85,
        position_unknown=0.85,
        )
    )

UR5E_CONFIGURATION.grip_motors.append(
    MotorConfig(
        name="finger_2_joint_1",
        motor=robot.getDevice("finger_2_joint_1"),
        position_red=0.85,
        position_blue=0.85,
        position_unknown=0.85,
        )
    )

UR5E_CONFIGURATION.grip_motors.append(
    MotorConfig(
        name="finger_middle_joint_1",
        motor=robot.getDevice("finger_middle_joint_1"),
        position_red=0.85,
        position_blue=0.85,
        position_unknown=0.85,
        )
    )

# Sensor tolerances 
UR5E_CONFIGURATION.all_sensors.append(
    SensorConfig(
        name="distance_sensor",
        sensor=robot.getDevice("distance sensor"),
        sensor_tol=500,
        note="Detect anything UNDER 500 units / mm."
    )
)

UR5E_CONFIGURATION.all_sensors.append(
    SensorConfig(
        name="shoulder_pan_joint_sensor",
        sensor=robot.getDevice("shoulder_pan_joint_sensor"),
        sensor_tol=0.1,
        note="We need to detect if anything blocks the arm as it is rotating to blue crate."
    )
)

UR5E_CONFIGURATION.all_sensors.append(
    SensorConfig(
        name="finger_1_joint_1_sensor",
        sensor=robot.getDevice("finger_1_joint_1_sensor"),
        sensor_tol=0.84,
        note="Less than tolerance means nothing is between grippers."
    )
)

UR5E_CONFIGURATION.all_sensors.append(
    SensorConfig(
        name="wrist_1_joint_sensor",
        sensor=robot.getDevice("wrist_1_joint_sensor"),
        sensor_tol=-2.4,
        note="Tolerance is max, must be less than to activate."
    )
)

UR5E_CONFIGURATION.all_sensors.append(
    SensorConfig(
        name="shoulder_lift_joint_sensor",
        sensor=robot.getDevice("shoulder_lift_joint_sensor"),
        sensor_tol=-1.40,
        note="Tolerance should be checked when determining obstruction."
    )
)


# ------------------- GLOBALS / TRACKERS ----------------------------


armstate = State.WAITING    # making the arm state machine
errorstate = State.NONE     # error state for handling errors
do_once = True              # allows stuff to happen once
obj_id = -1                 # tracked object id
colordetect = Color.NONE    # tracked color
timecounter = 0             # tick / time counter between state changes
grip_state = Grip.NONE      # tracked gripper state
red_count: int = 0          # tracked red can count
blue_count: int = 0         # tracked blue can count
unknown_count: int = 0      # tracked unknown color can count
total_time_out: float = 0.0 # tracked time total until timeout error
running: bool = True        # ensure loop is running
error_count: int = 0        # track errors


# ------------------- SETUPS ----------------------------

# camera setup
camera = robot.getDevice('sorting_camera')
camera.enable(TIMESTEP)
camera.recognitionEnable(TIMESTEP)
camera.enableRecognitionSegmentation()

# motor setups
for grip_motor in UR5E_CONFIGURATION.grip_motors:
    grip_motor.motor.setVelocity(2.0)

for arm_motor in UR5E_CONFIGURATION.arm_motors:
    arm_motor.motor.setVelocity(2.0)

# sensor setup
for sensor in UR5E_CONFIGURATION.all_sensors:
    sensor.sensor.enable(TIMESTEP)

open_gripper()


# ------------ simplified functional code ------------------


def reset_call() -> None:
    """
    Reset the arm to the default state.
    Sub-loop to run obstruction detection. If obstructed, end early.
    Modified states, so state in main-loop will continue to operate.
    """
    global timecounter, errorstate, armstate, robot
    for arm_motor in UR5E_CONFIGURATION.arm_motors:
        arm_motor.motor.setPosition(arm_motor.position_default)
    
    timeout = RESET_TIMEOUT
    while robot.step(TIMESTEP) != -1:
        if is_obstructed():
            timeout -= 1
            if timeout <= 0:
                for arm_motor in UR5E_CONFIGURATION.arm_motors:
                    arm_motor.motor.setVelocity(0.0)
                errorstate = ErrorState.OBSTRUCTED
                armstate = State.ERROR
                return False
        else:
            timeout = RESET_TIMEOUT
        
        if abs(UR5E_CONFIGURATION.all_sensors[4].sensor.getValue()) < 0.1:
            log("Arm reset complete.")
            armstate = State.WAITING
            return True

def waiting_call() -> None:
    """
    Active 'Waiting' state. Arm waits to detect any incoming cans of color.
    Contains empty-line timeout logic.
    """
    global errorstate, armstate
    if UR5E_CONFIGURATION.all_sensors[0].sensor.getValue() < UR5E_CONFIGURATION.all_sensors[0].sensor_tol:
        log("Found can")
        armstate = State.CLASSIFY
    elif time.time() - total_time_out >= TIMEOUT_MAX:
        # in order to detect timeout,
        # we need to track the time prior to this
        # then measure current time against tracked time
        errorstate = ErrorState.EMPTY_LINE
        armstate = State.ERROR            

def classify_call() -> None:
    """
    Determine color on can. If red or blue, set state of arm to pick up can.
    If unknown color, actively avoid can.
    """
    global armstate, do_once, errorstate, unknown_count
    detect_can_color()
    log(f"Can found: {obj_id} with color: {colordetect}")

    if colordetect == Color.RED or colordetect == Color.BLUE:
        armstate = State.PICK
    else:
        unknown_count += 1
        do_once = True
        armstate = State.ERROR
        errorstate = ErrorState.UNKNOWN_COLOR

def picker_call() -> None:
    """Grabs item. No movement yet."""
    global timecounter, armstate
    if UR5E_CONFIGURATION.all_sensors[0].sensor.getValue() < UR5E_CONFIGURATION.all_sensors[0].sensor_tol:
        timecounter = TIMESTEP_COUNTER
        # firmly grasp it
        log("Firmly grasping")
        close_gripper()  # MUHAMMAD: added
        armstate = State.TRANSFER

def transfer_call() -> None:
    """
    Our movement of arm. Logic to determine which crate to go to is set up here.
    It is based on the color of the can.

    Unknown color reports back error.
    """
    global timecounter, armstate, errorstate
    # move arm to specified destination
    if UR5E_CONFIGURATION.all_sensors[2].sensor.getValue() < UR5E_CONFIGURATION.all_sensors[2].sensor_tol:
        return

    log("Moving to crate!")
    if colordetect == Color.RED or colordetect == Color.BLUE:
        timecounter = TIMESTEP_COUNTER
        move_to_crate(colordetect, variable_amount=0.04)
        armstate = State.RELEASE
    else:
        errorstate = ErrorState.UNKNOWN_COLOR
        armstate = State.ERROR

def release_call() -> None:
    """
    Releases can from gripper. Then goes to verify.
    """
    global timecounter, armstate
    if UR5E_CONFIGURATION.all_sensors[3].sensor.getValue() >= UR5E_CONFIGURATION.all_sensors[3].sensor_tol:
        return

    open_gripper()  # MUHAMMAD: added
    timecounter = TIMESTEP_COUNTER * 16
    # let it go
    log("Letting go")
    armstate = State.VERIFY

def verify_call() -> None:
    """
    Verify that the can and the crate are of the same color.
    If can deposited into wrong crate or unknown color added to crate, error out.
    """
    global armstate, red_count, blue_count, errorstate, timecounter
    if detect_crate_color() == colordetect and colordetect == Color.RED:
        log("Verified red can to red crate!")
        red_count += 1
        for arm_motor in UR5E_CONFIGURATION.arm_motors:
            arm_motor.motor.setPosition(arm_motor.position_default)
        armstate = State.RETURN
    elif detect_crate_color() == colordetect and colordetect == Color.BLUE:
        log("Verified blue can to blue crate!")
        blue_count += 1
        for arm_motor in UR5E_CONFIGURATION.arm_motors:
            arm_motor.motor.setPosition(arm_motor.position_default)
        armstate = State.RETURN
    else:
        errorstate = ErrorState.WRONG_SORT
        armstate = State.ERROR

def return_home_call() -> None:
    """Returns home position"""
    global timecounter, do_once, armstate
    if UR5E_CONFIGURATION.all_sensors[3].sensor.getValue() <= -0.1:
        return
    timecounter = TIMESTEP_COUNTER
    log("Heading home")
    do_once = True
    armstate = State.WAITING

def error_state_call() -> None:
    """
    All error states. Checks against all potential errors.
    What we have:
     - empty_line
        - This happens when the timeout has reached max. There were no detected objects.
     - obstructed
        - Shoulder lift joint and sensor did not match, can was in way. exited and quit. Zeroed velocity.
     - unknown_color
        - Item color is not red or blue.
     - wrong_sort
        - wrong color to wrong bin or bin color does not match detected color
    """
    global armstate, running, timecounter, errorstate, error_count
    match errorstate:
        case ErrorState.NONE:
            pass

        case ErrorState.EMPTY_LINE:
            error_count +=1
            log(f"Error: no items detected for the last {TIMEOUT_MAX} seconds.")
            errorstate = ErrorState.NONE

        case ErrorState.OBSTRUCTED:
            error_count +=1
            log("Error: Obstruction detected! Stopped! Manual reset required.")
            running = False

        case ErrorState.UNKNOWN_COLOR:
            log("Error: Unknown color detected on can.")
            move_out_of_way()
            timecounter = TIMESTEP_COUNTER * 64
            armstate = State.RESET
            errorstate = ErrorState.NONE

        case ErrorState.WRONG_SORT:
            error_count +=1
            log("Error: Object sorted to wrong location. Sort not counted!")
            errorstate = ErrorState.NONE


# ------------------- MAIN LOOP ----------------------------

while robot.step(TIMESTEP) != -1 and running:
    # get the current object and it's color once
    if do_once:
        total_time_out = time.time()
        print_counters()
        do_once = False

    if timecounter <= 0:
        match armstate:
            case State.RESET:
                reset_call()

            case State.WAITING:
                waiting_call()

            case State.CLASSIFY:
                classify_call()
                
            case State.PICK:
                picker_call()
                
            case State.TRANSFER:
                transfer_call()
                
            case State.RELEASE:
                release_call()
            
            case State.VERIFY:
                verify_call()
            
            case State.RETURN:
                return_home_call()
            
            case State.ERROR:
                error_state_call()

    timecounter -= 1
