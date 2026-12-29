# Gesture Arm

A robot arm in ROS 2 Jazzy, controlled with your hands in front of a webcam.

Steer the arm by pinching and moving your hand, save two spots as A and B, work the gripper, or let the arm carry a block from A to B by itself. MoveIt 2 plans the motion, and the MuJoCo physics engine simulates the arm, the grip and the block.

![Steering the arm by hand, then the automatic task](media/preview.webp)

Steering, grabbing the block and the automatic task, at double speed. [Get the full video](media/demo.mp4?raw=true) (77 seconds, 9 MB).

## What you need

- Windows 11 with a webcam and Python 3.11
- WSL 2 with Ubuntu 24.04, ROS 2 Jazzy and MoveIt 2
- For the block: MuJoCo, see [Physics engine](#physics-engine)

## Start and stop

1. Double-click `Start Demo.bat`. The arm opens on the left half of the screen and the camera on the right half. The first time on a new computer it downloads 134 MB (needs Python 3.11).
2. Wait until the camera window shows `Arm: ready`, then hold a thumbs up.

- `Start Arm.bat` and `Start Finger Control.bat` open them one at a time.
- Close a window with its X. Closing RViz also stops the arm. `Stop All.bat` closes everything.
- Each can only be open once.

## Gestures

Hold each one still for about a second. A green bar shows the progress.

| One hand | What happens |
|---|---|
| thumbs up | robot ready: gestures count from now on |
| open palm, fingers straight | the arm goes home |
| only index finger up | this spot becomes A |
| index and middle finger up | this spot becomes B |
| pinch thumb and index finger, move your hand | the arm follows until you let go |
| fist | stop |

| Both hands, showing the same | What happens |
|---|---|
| open palms | the task: fetch the block, carry it to B, go home |
| index fingers up | open the gripper |
| index and middle fingers up | close the gripper |

- A fist works at any time. So does Space, with the camera window in front.
- After steering, an open palm must be held 2.5 seconds to go home, because you open your hand to let go.
- Pictures stay in memory. Only command words and hand movement are sent, and only inside this computer.

### Steering

| Your hand | The arm in RViz |
|---|---|
| right or left | right or left |
| up or down | up or down |
| more than 5 cm towards the camera, or away from it | back towards its base, or forward |

- The arm moves by how far your hand moved since the pinch began, like a computer mouse. To go further, let go, move your hand back and pinch again.
- The window shows how far the arm should go. `steering at limit` means that it cannot reach further.
- The arm may push the block aside, but it does not press down on top of it.

### The task

The arm fetches the block from wherever it stands, sets it down on the floor at B, and goes home. If the block is at B already, it goes to A. Only a fist or `stop` interrupts it. Do the gesture again to carry on.

### Saving A and B

- A and B must be at least 3 cm apart. Otherwise the point is not saved and the window shows `too close`.
- Saving is ignored while the arm is moving.
- Saved points are still there after a restart. Type `reset` in `Send Commands.bat` to go back to the points in `arm.yaml`.

## Typed commands

Double-click `Send Commands.bat` and type a command:

| Command | What happens |
|---|---|
| `a`, `b` | move to point A or B |
| `next` | move to the other point; after `stop`, carry on to where it was going |
| `home` | back to the start pose |
| `stop` | stop the arm where it is |
| `open`, `close` | move the gripper |
| `grip` | open if closed, close if open |
| `save_a`, `save_b` | save this spot as A or B |
| `save` | save as A, the next time as B |
| `reset` | go back to the points in `arm.yaml` |
| `block` | put the block back at its start |
| `task` | fetch the block and carry it to B, or to A if it is at B |

A new move is ignored while the arm is moving. The gripper can work during a move.

In Ubuntu, from `ros2_ws`:

```bash
./run.sh               # the arm, waiting for commands
./run.sh send next     # send one command from a second window
./run.sh check         # tests everything without windows in about a minute
./run.sh model         # only the model, with joint sliders
```

Built files go to `~/gesture_arm`. Press Ctrl+C to stop.

## Change A, B or the speed

Edit `ros2_ws/src/gesture_arm_control/config/arm.yaml` and restart. The gripper points straight down at both points. If a point is out of reach or under the floor, the arm stays put and the state becomes `failed`.

## How it works

webcam → `finger_control` (Windows) → `gesture_bridge` (Ubuntu) → `/arm/command` → `arm_commander` → MoveIt → `sim_driver` → `/joint_states` → RViz

| Package | Job |
|---|---|
| `gesture_arm_description` | the robot model |
| `gesture_arm_moveit_config` | MoveIt settings: joint groups, limits, planners |
| `gesture_arm_view` | RViz that closes without asking to save the view |
| `gesture_arm_control` | `arm_commander` turns commands into motion, `sim_driver` stands in for the motors, `gesture_bridge` receives finger commands |

| Topic | Type | Meaning |
|---|---|---|
| `/arm/command` | `std_msgs/String` | one command from the table above |
| `/arm/steer` | `geometry_msgs/Vector3` | while steering: metres from where the tool point was at `steer` |
| `/arm/state` | `std_msgs/String` | `ready`, `moving_to_a`, `at_a`, `stopped`, `failed`, `steering`, `steering_at_limit`, `steered`, `saved_a`, `too_close_to_a`, ... |
| `/arm/next_save` | `std_msgs/String` | `a` or `b`: the point that `save` replaces next |
| `/arm/gripper` | `std_msgs/String` | `opening`, `open`, `closing`, `closed`, `holding`, `failed` |
| `/arm/holding` | `std_msgs/Bool` | both fingers press on the block |
| `/block/pose` | `geometry_msgs/PoseStamped` | where the block is |

- A move between points goes up to 16 cm, across, and straight down, so that it does not knock over the block. If something in MoveIt's scene is in the way, the arm searches for a way around (OMPL).
- MoveIt knows where the block is. While the gripper holds it, the block counts as part of the arm. While steering, MoveIt ignores it, so that touching it does not stop the arm.
- Gripper commands skip MoveIt's planning and go straight to the gripper controller, so they work during a move.
- Steering takes 30 small steps per second. MoveIt's solver checks each one for reach and collisions. Speed limits and the allowed box are in `config/arm.yaml`.
- A saved point keeps the joint angles, so the arm returns in exactly the same shape. They are kept in `~/gesture_arm/saved_points.json`.
- `sim_driver` runs MuJoCo in real time (`physics.py`), using the same robot model as RViz and MoveIt. The motors have limited force, and the block is held only by friction.
- `sim_driver` offers the same actions as the standard joint trajectory controller, so real motor controllers can replace it.

## Change the gestures

`finger_control/gestures.py` holds the gesture rules. The numbers at its top set how far to bend and how long to hold. `GAIN` in `finger_control/steering.py` sets how far the arm moves for a hand movement. With several cameras, run `finger_control.py --camera 1`. To see why a gesture is not recognised, run it with `--numbers`, which prints the finger angles.

Ubuntu cannot see the webcam, so tracking runs on Windows and talks to `gesture_bridge` through port 47700 on this computer.

## The robot

| Joint | Moves | Range |
|---|---|---|
| `base_joint` | whole arm left and right | ±175° |
| `shoulder_joint` | upper arm forward and back | ±100° |
| `elbow_joint` | forearm forward and back | ±138° |
| `wrist_roll_joint` | forearm twist | ±175° |
| `wrist_pitch_joint` | hand up and down | ±132° |
| `hand_roll_joint` | gripper twist | ±175° |
| `left_finger_joint` | gripper: 0 closed, 0.04 open (8 cm gap) | 0 to 0.04 m |

- `right_finger_joint` copies the left finger, so the gripper needs one command.
- `tcp` is the point between the fingertips. This is what goes to A and B.
- Sizes are at the top of `gesture_arm_description/urdf/gesture_arm.urdf.xacro`.
- Masses and joint limits are estimates, not taken from real parts.

## Physics engine

MuJoCo sits in `~/gesture_arm_deps`. `run.sh` copies it from the BioSim project if that is set up. On another computer, install it once in Ubuntu (needs `python3-pip`):

```bash
python3 -m pip install --target ~/gesture_arm_deps --no-deps mujoco==4.2.0 mujoco-core==4.2.0 absl-py etils glfw pyopengl importlib_resources typing_extensions zipp fsspec
```

Without it, everything works except the block. The size and weight of the block are in `config/arm.yaml`.

## Good to know

- MoveIt prints `No 3D sensor plugin(s) defined`, and may print an error while it closes. Neither affects the arm.
