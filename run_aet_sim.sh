#!/bin/bash
# ==============================================================
#  AET — Aerial Elephant Trunk
#  UAV + Continuum Arm Joint Simulation Launcher
# ==============================================================

set -e

WS_DIR="/home/zzk/ZZK/AET/aet_ws"
SOURCE_CMD="source /opt/ros/noetic/setup.bash && source $WS_DIR/devel/setup.bash"

echo "============================================="
echo "  AET: Aerial Elephant Trunk"
echo "  UAV + Continuum Arm Joint Simulation"
echo "============================================="

if [ "$1" == "teleop" ]; then
    echo ""
    echo "Starting simulation + teleop..."
    echo ""
    echo "  Keyboard controls:"
    echo "    UAV: w/s=forward/back  a/d=left/right  r/f=up/down  q/e=yaw  space=stop"
    echo "    Arm: u/j=sec1_alpha+/-  i/k=sec1_beta+/-  o/l=sec2_alpha+/-"
    echo "         p/;=sec2_beta+/-   [/]=sec3_alpha+/-  \\/'=sec3_beta+/-"
    echo ""
    echo "  CTRL-C to quit."
    echo ""

    # Launch simulator + RViz in background
    bash -c "$SOURCE_CMD && roslaunch kinematics_model joint_simulation.launch" &
    SIM_PID=$!
    sleep 4

    # Teleop in foreground
    bash -c "$SOURCE_CMD && rosrun kinematics_model teleop_keyboard"

    kill $SIM_PID 2>/dev/null
    wait $SIM_PID 2>/dev/null

elif [ "$1" == "sim" ]; then
    echo ""
    echo "Simulation only (no RViz)..."
    bash -c "$SOURCE_CMD && roslaunch kinematics_model joint_simulation.launch gui:=false"

elif [ "$1" == "rviz" ]; then
    echo ""
    echo "RViz visualization..."
    bash -c "$SOURCE_CMD && roslaunch kinematics_model visualize.launch"

else
    echo ""
    echo "Usage:"
    echo "  bash run_aet_sim.sh            — this help"
    echo "  bash run_aet_sim.sh teleop     — simulation + keyboard teleop + RViz"
    echo "  bash run_aet_sim.sh sim        — headless simulation (no RViz)"
    echo "  bash run_aet_sim.sh rviz       — RViz visualization"
    echo ""
    echo "Manual launch:"
    echo "  source /opt/ros/noetic/setup.bash"
    echo "  source $WS_DIR/devel/setup.bash"
    echo "  roslaunch kinematics_model joint_simulation.launch"
    echo ""
    echo "  # In another terminal for teleop:"
    echo "  rosrun kinematics_model teleop_keyboard"
fi
