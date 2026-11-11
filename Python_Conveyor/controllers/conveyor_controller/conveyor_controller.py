
from controller import Supervisor

# ==========================================
# 1. INITIALIZE WEBOTS
# ==========================================

robot = Supervisor()
timestep = int(robot.getBasicTimeStep())

print("===================================")
print("   PYTHON CONVEYOR SORTING SYSTEM")
print("===================================")


# ==========================================
# 2. CONVEYOR SETTINGS
# ==========================================

CONVEYOR_SPEED = 0.15
CONVEYOR_START = -2.5
CONVEYOR_END = 1.15


# ==========================================
# 3. DETECT COLORED CUBES
# ==========================================

cubes = {
    "RED": robot.getFromDef("RED_CUBE"),
    "GREEN": robot.getFromDef("GREEN_CUBE"),
    "BLUE": robot.getFromDef("BLUE_CUBE"),
    "YELLOW": robot.getFromDef("YELLOW_CUBE")
}

cube_positions = {}

for color, cube in cubes.items():

    if cube is None:
        print(f"ERROR: {color}_CUBE not found!")
        raise SystemExit

    cube_positions[color] = cube.getField("translation")

print("All four colored cubes detected!")


# ==========================================
# 4. INITIALIZE GRIPPER MOTORS
# ==========================================

left_gripper = robot.getDevice("LEFT_GRIPPER_MOTOR")
right_gripper = robot.getDevice("RIGHT_GRIPPER_MOTOR")

if left_gripper is None or right_gripper is None:
    print("ERROR: Gripper motor not found!")
    raise SystemExit

left_gripper.setVelocity(0.005)
right_gripper.setVelocity(0.005)

print("Left gripper motor detected!")
print("Right gripper motor detected!")


# ==========================================
# 5. GRIPPER MOVEMENT SETTINGS
# ==========================================

OPEN_POSITION = -0.10
CLOSE_POSITION = 0.10

GRIPPER_WAIT_STEPS = 2000

print("Gripper system initialized!")


# ==========================================
# 6. MAIN SIMULATION LOOP
# ==========================================

print("Starting conveyor and gripper test...")

while robot.step(timestep) != -1:

    # --------------------------------------
    # OPEN BOTH GRIPPER FINGERS
    # --------------------------------------

    print("Opening gripper...")

    left_gripper.setPosition(OPEN_POSITION)
    right_gripper.setPosition(OPEN_POSITION)

    for _ in range(GRIPPER_WAIT_STEPS):

        if robot.step(timestep) == -1:
            raise SystemExit

    # --------------------------------------
    # CLOSE BOTH GRIPPER FINGERS
    # --------------------------------------

    print("Closing gripper...")

    left_gripper.setPosition(CLOSE_POSITION)
    right_gripper.setPosition(CLOSE_POSITION)

    for _ in range(GRIPPER_WAIT_STEPS):

        if robot.step(timestep) == -1:
            raise SystemExit

    # --------------------------------------
    # MOVE COLORED CUBES ON CONVEYOR
    # --------------------------------------

    for color, position_field in cube_positions.items():

        position = position_field.getSFVec3f()

        position[0] += CONVEYOR_SPEED * timestep / 1000.0

        if position[0] > CONVEYOR_END:

            position[0] = CONVEYOR_START

            print(f"{color} cube returned to conveyor start")

        position_field.setSFVec3f(position)
