#!/bin/bash
# SUPER 仿真栈：perfect_drone + fsm_node，共用 configs/sim.yaml。
set -eo pipefail

# catkin 的 setup.bash 不兼容 nounset，加载完成后再开。
source /opt/ros/noetic/setup.bash
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SUPER_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
source "$SUPER_ROOT/devel/setup.bash"
set -u

CONFIG="${SUPER_PLANNER_CONFIG:-$SUPER_ROOT/configs/sim.yaml}"
[ -f "$CONFIG" ] || { echo "错误: SUPER 配置不存在: $CONFIG" >&2; exit 2; }

PCD_ARGS=()
# SUPER_SIM_CLOUDS=0 时只保留 odom/TF，点云交给 SensorSim；用不存在的路径
# 覆盖 sim.yaml 的 pcd_name 回退，perfect_drone 会跳过点云发布。
if [ "${SUPER_SIM_CLOUDS:-1}" = "0" ]; then
    PCD_ARGS=(pcd_path:=/nonexistent/lidarsim-disabled.pcd)
elif [ -n "${PCD_FILE:-}" ]; then
    PCD_ARGS=(pcd_path:="$PCD_FILE")
fi

exec roslaunch super_planner sim.launch \
    config_path:="$CONFIG" "${PCD_ARGS[@]}"
