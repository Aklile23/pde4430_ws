#!/bin/bash
# Start the whole project in four terminal tabs: the sim, Nav2, the object detector and the mission.
#
#   ./start.sh                  the fixed layout
#   ./start.sh random           a new random layout
#   ./start.sh random 85565     a random layout by its seed
#
# Each tab waits for the one before it to be ready. Close the tabs (or Ctrl-C in each) to stop.

WS="$(cd "$(dirname "$0")" && pwd)"
LAYOUT=${1:-fixed}
SEED=${2:--1}
LOG=$(mktemp -d)                      # each tab also writes here, so this script can see when it is ready

command -v gnome-terminal > /dev/null || { echo "this script needs gnome-terminal; use the four commands in the README instead"; exit 1; }
[ -f "$WS/install/setup.bash" ] || { echo "build the workspace first: colcon build --symlink-install"; exit 1; }

# tab TITLE NAME COMMAND: run COMMAND in a new tab with the workspace sourced, and keep the tab open after it
tab() {
    gnome-terminal --tab --title="$1" -- bash -c \
        "source /opt/ros/jazzy/setup.bash; source '$WS/install/setup.bash'; $3 2>&1 | tee '$LOG/$2.log'; exec bash"
}

# wait_for NAME TEXT COUNT: wait (up to 2 minutes) until TEXT has shown COUNT times in that tab
wait_for() {
    for _ in $(seq 60); do
        [ "$(grep -c "$2" "$LOG/$1.log" 2> /dev/null || true)" -ge "$3" ] 2> /dev/null && return
        sleep 2
    done
    echo "$1 is not ready after 2 minutes; look at its tab"; exit 1
}

echo "starting the sim ($LAYOUT layout)"
tab "sim" sim "ros2 launch bayrobot_gazebo sim.launch.py rviz:=false layout:=$LAYOUT seed:=$SEED"
wait_for sim "All three objects spawned" 1

echo "starting Nav2"
tab "nav2" nav "ros2 launch bayrobot_navigation navigation.launch.py"
wait_for nav "Managed nodes are active" 2

echo "starting the object detector and the mission"
tab "detector" detector "ros2 run bayrobot_tasks object_detector --ros-args -p use_sim_time:=true"
sleep 5
tab "mission" mission "ros2 run bayrobot_tasks push_mission --ros-args -p use_sim_time:=true"
