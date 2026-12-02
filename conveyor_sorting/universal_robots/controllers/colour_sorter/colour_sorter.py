"""colour_sorter controller."""

# You may need to import some classes of the controller module. Ex:
#  from controller import Robot, Motor, DistanceSensor
from controller import Robot
from math import pi  # pi for rotation configuration (rad)
from datetime import datetime  # for timestamps
from enum import Enum  # for classification

# print(pi)
# print(datetime.now())

# arm state machine
class State(Enum):
    NONE = 0
    WAITING = 1
    CLASSIFY = 2
    PICK = 3
    TRANSFER = 4
    RELEASE = 5
    RETURN = 6
    ERROR = 7
    STOP = 8

# color identification enum
class Color(Enum):
    NONE = 0
    RED = 1
    BLUE = 2
    UNKNOWN = 3  # MUHAMMAD: new value, an object with another colour (e.g. green)
    
# color identification
def convert_to_color(_r: float, _g: float, _b: float) -> Color:
    R = int(_r*255)
    G = int(_g*255)
    B = int(_b*255)
    
    if R == 255 and B == 0 and G == 0:
        log("Can is red!")
        return Color.RED
    elif B == 255 and R == 0 and G == 0:
        log("Can is blue!")
        return Color.BLUE
    else:
        log("Color does not match!")
        return Color.UNKNOWN  # MUHAMMAD: was Color.NONE

# time stamp for printouts
def log(info = ""):
    print(f"[{str(datetime.now()).split(' ')[1]}] {info}")

# create the Robot instance.
robot = Robot()
# log starting message
log("simulating")
# making the arm state machine
armstate = State.WAITING
timecounter = 0

# get the time step of the current world.
timestep = int(robot.getBasicTimeStep())

# camera setup
camera = robot.getDevice('sorting_camera')
camera.enable(timestep)
camera.recognitionEnable(timestep)

# allows stuff to happen once
do_once = True
# set object ID
obj_id = -1
# set object color
colordetect = Color.NONE

# MUHAMMAD: ---------- gripper setup (new) ----------
# finger names and close value are taken from the ure_can_grasper example
FINGER_NAMES = ("finger_1_joint_1", "finger_2_joint_1", "finger_middle_joint_1")
CLOSE_POSITION = 0.85   # rad

fingers = []
for name in FINGER_NAMES:
    finger = robot.getDevice(name)
    if finger is None:
        raise RuntimeError("Finger motor not found: " + name)
    finger.setVelocity(min(0.5, finger.getMaxVelocity()))  # slow and safe
    fingers.append(finger)

# gripper states
class Grip(Enum):
    OPEN = 0
    CLOSED = 1

grip_state = Grip.OPEN

def open_gripper():
    global grip_state
    for f in fingers:
        f.setPosition(f.getMinPosition())
    grip_state = Grip.OPEN
    log("Gripper: open")

def close_gripper():
    global grip_state
    for f in fingers:
        # min() keeps the target inside the motor limit
        f.setPosition(min(CLOSE_POSITION, f.getMaxPosition()))
    grip_state = Grip.CLOSED
    log("Gripper: closed")

open_gripper()   # start with the gripper open
# MUHAMMAD: ---------- end of gripper setup ----------

# MUHAMMAD: ---------- counters (new) ----------
# each counter goes up ONCE per object, never on every loop step
red_count = 0
blue_count = 0
unknown_count = 0

def print_counters():
    log(f"COUNTERS red={red_count} blue={blue_count} unknown={unknown_count}")
# MUHAMMAD: ---------- end of counters ----------

# Main loop:
# - perform simulation steps until Webots is stopping the controller
while robot.step(timestep) != -1:
    # get the current object and it's color once
    if do_once:
        robjects = camera.getRecognitionObjects()
        for robj in robjects:
            # inspect
            obj_id = robj.getId()
            r,g,b = robj.getColors()[:3]
            colordetect = convert_to_color(r,g,b)
            do_once = False
            
    if timecounter <= 0:
        match armstate:
            case State.WAITING:
                timecounter = 8
                # waiting for a can to arrive within sensor
                log("Waiting for a can")
                armstate = State.CLASSIFY
                
            case State.CLASSIFY:
                timecounter = 8
                # color of can determination and specified destination
                # use colordetect here
                log(f"Can found: {obj_id} with color: {colordetect}")
                # MUHAMMAD: changed, only red or blue goes on to PICK
                if colordetect == Color.RED or colordetect == Color.BLUE:
                    log("Tracking to crate of same color")
                    armstate = State.PICK
                else:
                    # MUHAMMAD: unknown colour or nothing seen, do NOT pick it up
                    unknown_count += 1
                    print_counters()
                    do_once = True
                    armstate = State.WAITING
                
            case State.PICK:
                timecounter = 8
                # firmly grasp it
                log("Firmly grasping")
                armstate = State.TRANSFER
                close_gripper()  # MUHAMMAD: added
                
            case State.TRANSFER:
                timecounter = 8
                # move arm to specified destination
                log("Moving to crate!")
                armstate = State.RELEASE
                
            case State.RELEASE:
                timecounter = 8
                # let it go
                log("Letting go")
                # MUHAMMAD: count the object once, when it is released
                if colordetect == Color.RED:
                    red_count += 1
                elif colordetect == Color.BLUE:
                    blue_count += 1
                print_counters()
                armstate = State.RETURN
                open_gripper()  # MUHAMMAD: added
            
            case State.RETURN:
                timecounter = 8
                # baby come back
                log("Heading home")
                colordetect = Color.NONE  # MUHAMMAD: reset so an old colour is not reused
                do_once = True
                armstate = State.WAITING
            
            case State.ERROR:
                timecounter = 8
                # if obstruction, stop
                log("Obstruction detected! Stopped!")
                armstate = State.STOP
                # if wrong color
                # armstate = State.IDKDEPENDSWHATWEAREDOING

    timecounter -= 1