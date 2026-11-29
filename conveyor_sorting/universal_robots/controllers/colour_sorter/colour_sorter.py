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
        return Color.NONE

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
                log("Tracking to crate of same color")
                # if color is correct
                armstate = State.PICK
                # if color is wrong
                # armstate = State.ERROR
                
            case State.PICK:
                timecounter = 8
                # firmly grasp it
                log("Firmly grasping")
                armstate = State.TRANSFER
                
            case State.TRANSFER:
                timecounter = 8
                # move arm to specified destination
                log("Moving to crate!")
                armstate = State.RELEASE
                
            case State.RELEASE:
                timecounter = 8
                # let it go
                log("Letting go")
                armstate = State.RETURN
            
            case State.RETURN:
                timecounter = 8
                # baby come back
                log("Heading home")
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