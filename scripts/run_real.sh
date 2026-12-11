#!/bin/bash
# SUPER 实机规划器：只启动 fsm_node，读取 configs/real.yaml。
set -eo pipefail

# catkin 的 setup.bash 不兼容 nounset，加载完成后再开。
source /opt/ros/noetic/setup.bash
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SUPER_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
source "$SUPER_ROOT/devel/setup.bash"
set -u

CONFIG="${SUPER_PLANNER_CONFIG:-$SUPER_ROOT/configs/real.yaml}"
[ -f "$CONFIG" ] || { echo "错误: SUPER 配置不存在: $CONFIG" >&2; exit 2; }

exec roslaunch super_planner real.launch config_path:="$CONFIG"
