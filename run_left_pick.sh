#!/usr/bin/env bash
set -e
cd -- "$(dirname -- "$0")"
workspace="$HOME/.cache/sirius-pick-moveit/devel/setup.bash"
if [[ ! -r "$workspace" ]]; then
    echo "找不到 $workspace，请先按 actions/model_client/README.md 构建 ROS 工作空间。" >&2
    exit 1
fi
load_workspace() { source "$workspace"; }
load_workspace
exec /usr/bin/python3 -m actions.model_client.left_pick "$@"
