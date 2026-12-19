#!/usr/bin/env bash
# 用子进程隔离工作空间，不修改用户的 .zshrc。
set -e
pkg=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
ws=$(cd "$pkg/../.." && pwd)
px4=${PX4_DIR:-"$HOME/PX4-Autopilot"}
if [[ ! -f "$ws/devel/setup.bash" ]]; then
    echo "请先在 $ws 运行 catkin_make" >&2
    exit 1
fi
source "$ws/devel/setup.bash"
gazebo="$px4/Tools/simulation/gazebo"
if [[ ! -f "$gazebo/setup_gazebo.bash" ]]; then
    gazebo="$px4/Tools"
fi
source "$gazebo/setup_gazebo.bash" "$px4" "$px4/build/px4_sitl_default"
# 课程 VM 的 simulation/gazebo 目录中 Iris 被改装过，优先使用课程原版。
models="$gazebo/sitl_gazebo"
if [[ -f "$px4/Tools/sitl_gazebo/models/iris/iris.sdf" ]]; then
    models="$px4/Tools/sitl_gazebo"
fi
export GAZEBO_MODEL_PATH="$models/models:$GAZEBO_MODEL_PATH"
export ROS_PACKAGE_PATH="$models:$px4:$ROS_PACKAGE_PATH"
export GAZEBO_MODEL_DATABASE_URI=""
export DISPLAY="${DISPLAY:-:0}"
cd "$ws"
case "${1:-}" in
    check)
        test -x "$px4/build/px4_sitl_default/bin/px4"
        test -r "$(rospack find mavlink_sitl_gazebo)/models/iris/iris.sdf"
        gz sdf -k "$pkg/worlds/pillar.world"
        roslaunch --nodes pillar_orbit_cpp sim.launch
        roslaunch --args=/pillar_orbit pillar_orbit_cpp sim.launch
        ;;
    control) shift; exec roslaunch pillar_orbit_cpp control.launch "$@" ;;
    *) exec roslaunch pillar_orbit_cpp sim.launch "$@" ;;
esac
