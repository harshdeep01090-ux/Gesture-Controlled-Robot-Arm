#!/bin/bash
# Builds the arm packages and starts them.
#   ./run.sh               the arm with MoveIt, waiting for commands
#   ./run.sh send          type commands to the running arm (from a second window)
#   ./run.sh send next     send one command
#   ./run.sh check         runs every command without windows and says PASS or FAIL
#   ./run.sh stop          stops the arm
#   ./run.sh model         only the model, with joint sliders
#   ./run.sh build         only builds
# Launch settings can follow, for example: ./run.sh arm rviz:=false
# Built files go to ~/gesture_arm, because building on the Windows drive is slow.
set -e
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/jazzy/setup.bash
what="${1:-arm}"
shift || true
if [ "$what" = send ]; then
  source ~/gesture_arm/install/setup.bash
  exec ros2 run gesture_arm_control send "$@"
fi
if [ "$what" = stop ]; then
  pkill -INT -f '[a]rm.launch.py' && echo 'The arm is stopping.' || echo 'The arm is not running.'
  exit 0
fi
if [ "$what" = arm ] && pgrep -f '[a]rm.launch.py' > /dev/null; then
  echo 'The arm is already running. Close its RViz window, or run Stop All.bat.' >&2
  exit 1
fi
mkdir -p ~/gesture_arm
(cd ~/gesture_arm && colcon --log-base log build --base-paths "$here/src" --symlink-install \
  --event-handlers console_direct- desktop_notification-)
source ~/gesture_arm/install/setup.bash
# MuJoCo has its own folder. If the BioSim project already has it, copy it from there.
deps=~/gesture_arm_deps
if [ ! -d $deps/mujoco ] && [ -d ~/biosim_deps/mujoco ]; then
  mkdir -p $deps
  cp -r ~/biosim_deps/{mujoco,mujoco.libs,mujoco_core,mujoco_core.libs,absl,etils,glfw,OpenGL} $deps/ 2>/dev/null || true
  cp -r ~/biosim_deps/{importlib_resources,zipp,fsspec,typing_extensions.py} $deps/ 2>/dev/null || true
fi
export PYTHONPATH="$deps:$PYTHONPATH"
physics=true
if [ "$what" != model ] && [ "$what" != build ] && ! python3 -c 'import mujoco' 2>/dev/null; then
  echo "MuJoCo is missing, so there is no physics and no block. See README.md." >&2
  physics=false
fi
case "$what" in
  build) ;;
  arm)
    # Closing this window must also end the arm
    trap 'kill -INT $arm 2>/dev/null' HUP INT TERM
    ros2 launch gesture_arm_control arm.launch.py physics:=$physics "$@" & arm=$!
    # Ubuntu does not notice a closed Windows window, but the program that started this one is gone then
    parent=$(ps -o ppid= -p $$)
    (while kill -0 $arm 2>/dev/null; do
      [ "$(ps -o ppid= -p $$)" = "$parent" ] || { kill -INT $arm; break; }
      sleep 1
    done) &
    wait $arm || true
    wait $arm 2>/dev/null || true ;;
  model) exec ros2 launch gesture_arm_description display.launch.py "$@" ;;
  check)
    # Five arms side by side, each in its own ROS domain, apart from an arm that is running
    domain=60
    for part in moves carry steer directions task; do
      ROS_DOMAIN_ID=$domain ros2 launch gesture_arm_control arm.launch.py rviz:=false check:=true \
        part:=$part points_file:=none physics:=$physics "$@" > ~/gesture_arm/check_$part.txt 2>&1 &
      domain=$((domain + 1))
    done
    wait
    good=0
    for part in moves carry steer directions task; do
      echo "== $part (all messages: ~/gesture_arm/check_$part.txt)"
      grep -E 'check_arm-[0-9]+\] ' ~/gesture_arm/check_$part.txt | sed 's/^[^]]*\] //' || true
      grep -q 'PASS$' ~/gesture_arm/check_$part.txt || good=1
    done
    exit $good ;;
  *) echo "Unknown: $what. Use arm, send, stop, check, model or build." >&2; exit 1 ;;
esac
