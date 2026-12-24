#!/usr/bin/env bash
# Quick-mode shortcuts and isolated launchers for semantic-amr-ros2-humble
# (Ubuntu 22.04 LTS + ROS 2 Humble + Gazebo Classic 11 + CycloneDDS).
#
# Usage 1 (recommended — add to ~/.bashrc):
#   source ~/semantic_amr_ws/scripts/env_shortcuts.sh
#   amr_help
#
# Usage 2 (run directly without modifying ~/.bashrc):
#   ./scripts/env_shortcuts.sh sim_up
#   ./scripts/env_shortcuts.sh go_to "bottle"
#
# Isolation guarantee: every launcher clears AMENT_PREFIX_PATH, CMAKE_PREFIX_PATH,
# COLCON_PREFIX_PATH, and PYTHONPATH before sourcing /opt/ros/humble/setup.bash
# and sets RMW_IMPLEMENTATION=rmw_cyclonedds_cpp so other workspaces (e.g. ~/ros2_ws)
# never leak into builds or runtime.

# Resolve workspace root from this script's location (works in bash and zsh).
_amr_detect_ws() {
  local src_path=""
  if [[ -n "${BASH_SOURCE[0]:-}" ]]; then
    src_path="${BASH_SOURCE[0]}"
  elif [[ -n "${ZSH_VERSION:-}" ]]; then
    eval 'src_path="${(%):-%x}"'
  else
    src_path="$0"
  fi
  if [[ -n "$src_path" && -f "$src_path" ]]; then
    (cd "$(dirname "$src_path")/.." && pwd)
  elif [[ -d "$HOME/semantic_amr_ws" ]]; then
    printf '%s\n' "$HOME/semantic_amr_ws"
  else
    pwd
  fi
}

export SEMANTIC_AMR_WS="${SEMANTIC_AMR_WS:-$(_amr_detect_ws)}"

# Source ROS 2 Humble (+ this workspace's install/) in a clean, isolated environment.
# Pass "base" as $1 to skip install/setup.bash (used by ws_build before building).
amr_env() {
  local mode="${1:-full}"
  if [[ ! -f /opt/ros/humble/setup.bash ]]; then
    echo "ERROR: /opt/ros/humble/setup.bash not found. ROS 2 Humble is required." >&2
    return 1
  fi

  # Temporarily relax nounset (-u) because ROS 2 Humble's setup.bash reads
  # optional variables such as AMENT_TRACE_SETUP_FILES without defaults.
  local had_nounset=0
  case $- in
    *u*) had_nounset=1; set +u ;;
  esac

  unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

  # Graphics & Gazebo stability guards (Ubuntu 22.04 Wayland + Mesa 23.2 LLVMpipe):
  # - LP_NUM_THREADS=1 avoids swrast_dri.so malloc_consolidate() SIGABRT crashes in RViz2/Ogre.
  # - QT_QPA_PLATFORM=xcb forces X11/XWayland for gzclient and rviz2.
  # - GAZEBO_MODEL_DATABASE_URI="" prevents gzclient hanging on the EOL model database.
  export LP_NUM_THREADS="${LP_NUM_THREADS:-1}"
  export QT_QPA_PLATFORM="${QT_QPA_PLATFORM:-xcb}"
  export GAZEBO_MODEL_DATABASE_URI=""

  # Ensure Gazebo Classic resolves model://mini_bot_description/meshes/*.stl.
  local mb_models="${SEMANTIC_AMR_WS}/install/mini_bot_description/share"
  if [[ -d "$mb_models" && ":${GAZEBO_MODEL_PATH:-}:" != *":${mb_models}:"* ]]; then
    export GAZEBO_MODEL_PATH="${mb_models}:/usr/share/gazebo-11/models${GAZEBO_MODEL_PATH:+:${GAZEBO_MODEL_PATH}}"
  fi

  # Auto-detect desktop XWayland display when invoked over SSH/tmux.
  if [[ -z "${DISPLAY:-}" && -S /tmp/.X11-unix/X0 ]]; then
    export DISPLAY=:0
  fi
  if [[ -z "${XAUTHORITY:-}" ]]; then
    local xauth_file
    xauth_file="$(ls -1 "/run/user/$(id -u)"/.mutter-Xwaylandauth* 2>/dev/null | head -n 1 || true)"
    if [[ -n "$xauth_file" ]]; then
      export XAUTHORITY="$xauth_file"
    fi
  fi

  if [[ "$mode" != "base" && -f "${SEMANTIC_AMR_WS}/install/setup.bash" ]]; then
    # shellcheck disable=SC1091
    source "${SEMANTIC_AMR_WS}/install/setup.bash"
  fi

  if [[ "$had_nounset" -eq 1 ]]; then
    set -u
  fi
}

# Full stack: Gazebo Classic GUI + RViz2 + SLAM Toolbox + Nav2 + semantic_mapper + fault_monitor.
# Extra launch arguments are forwarded, e.g.: sim_up explore:=true
sim_up() {
  (
    set -e
    amr_env
    if pgrep -x gzserver >/dev/null 2>&1; then
      echo "WARNING: gzserver is already running. Run 'sim_kill' first if Gazebo fails to open." >&2
    fi
    cd "${SEMANTIC_AMR_WS}"
    exec ros2 launch mini_bot_bringup sim.launch.py \
      gui:=true rviz:=true slam:=true perception:=true nav2:=true "$@"
  )
}

# Gazebo Classic GUI + robot spawn + ros2_control only (no SLAM, Nav2, perception, or RViz2).
gz_sim() {
  (
    set -e
    amr_env
    if pgrep -x gzserver >/dev/null 2>&1; then
      echo "WARNING: gzserver is already running. Run 'sim_kill' first if Gazebo fails to open." >&2
    fi
    cd "${SEMANTIC_AMR_WS}"
    exec ros2 launch mini_bot_bringup sim.launch.py \
      gui:=true rviz:=false slam:=false perception:=false nav2:=false "$@"
  )
}

# Full stack headless (no Gazebo GUI, no RViz2 — lighter CPU usage on VMs/SSH).
sim_headless() {
  (
    set -e
    amr_env
    cd "${SEMANTIC_AMR_WS}"
    exec ros2 launch mini_bot_bringup sim.launch.py \
      gui:=false rviz:=false slam:=true perception:=true nav2:=true "$@"
  )
}

# RViz2 with the project's preconfigured view_bot.rviz and /bot_1 TF remappings.
# Pass "real" or "--real" to run with use_sim_time:=false.
rviz_up() {
  (
    set -e
    amr_env
    local use_sim_time="true"
    local extra_args=()
    for arg in "$@"; do
      case "$arg" in
        real|--real) use_sim_time="false" ;;
        *) extra_args+=("$arg") ;;
      esac
    done

    local rviz_cfg=""
    if command -v ros2 >/dev/null 2>&1; then
      local pkg_prefix
      pkg_prefix="$(ros2 pkg prefix mini_bot_bringup 2>/dev/null || true)"
      if [[ -n "$pkg_prefix" && -f "${pkg_prefix}/share/mini_bot_bringup/rviz/view_bot.rviz" ]]; then
        rviz_cfg="${pkg_prefix}/share/mini_bot_bringup/rviz/view_bot.rviz"
      fi
    fi
    if [[ -z "$rviz_cfg" ]]; then
      rviz_cfg="${SEMANTIC_AMR_WS}/src/mini_bot_bringup/rviz/view_bot.rviz"
    fi
    if [[ ! -f "$rviz_cfg" ]]; then
      echo "ERROR: RViz config not found: ${rviz_cfg}" >&2
      return 1
    fi

    exec ros2 run rviz2 rviz2 -d "$rviz_cfg" "${extra_args[@]}" \
      --ros-args -r __ns:=/bot_1 \
      -p "use_sim_time:=${use_sim_time}" \
      -r /tf:=/bot_1/tf \
      -r /tf_static:=/bot_1/tf_static
  )
}

# Send a quick semantic navigation goal to /bot_1/resolve_semantic_goal.
# Usage: go_to "bottle" [min_confidence]
go_to() {
  local target="${1:-}"
  local min_conf="${2:-0.3}"
  if [[ -z "$target" ]]; then
    echo 'Usage: go_to "<label>" [min_confidence]' >&2
    echo 'Example: go_to "bottle"   or   go_to "chair" 0.4' >&2
    return 2
  fi
  # Escape single quotes for ROS 2 YAML goal parsing.
  local escaped="${target//\'/\'\'}"
  (
    set -e
    amr_env
    exec ros2 action send_goal /bot_1/resolve_semantic_goal \
      mini_bot_interfaces/action/ResolveSemanticGoal \
      "{query: 'go to the ${escaped}', label: '${escaped}', min_confidence: ${min_conf}, nearest_to_robot: true}" \
      --feedback
  )
}

# Cleanly terminate stray Gazebo, RViz2, Nav2, SLAM, perception, and ROS 2 launch processes.
sim_kill() {
  local patterns=(
    '[g]zserver'
    '[g]zclient'
    '[g]azebo'
    '[r]viz2'
    '[r]os2 launch mini_bot_bringup'
    '[r]obot_state_publisher'
    '[a]sync_slam_toolbox_node'
    '[s]emantic_mapper'
    '[s]emantic_goal_server'
    '[f]rontier_explorer'
    '[f]ault_monitor_node'
    '[c]ontroller_server'
    '[p]lanner_server'
    '[b]ehavior_server'
    '[b]t_navigator'
    '[l]ifecycle_manager'
    '[s]pawn_entity.py'
    '[t]opic_tools/relay'
  )

  echo "==> Sending SIGTERM to stray ROS 2 / Gazebo / RViz2 processes..."
  local pat
  for pat in "${patterns[@]}"; do
    pkill -TERM -f "$pat" 2>/dev/null || true
  done
  sleep 1
  for pat in "${patterns[@]}"; do
    pkill -KILL -f "$pat" 2>/dev/null || true
  done

  if command -v ros2 >/dev/null 2>&1; then
    ros2 daemon stop >/dev/null 2>&1 || true
  fi
  echo "==> Clean reset complete."
}

# Isolated Release colcon build (pass package names to build a subset).
# Example: ws_build   or   ws_build mini_bot_description mini_bot_bringup
ws_build() {
  (
    set -e
    amr_env base
    cd "${SEMANTIC_AMR_WS}"
    if [[ "$#" -gt 0 ]]; then
      colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release --packages-select "$@"
    else
      colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
    fi
  )
  local rc=$?
  if [[ "$rc" -eq 0 ]]; then
    amr_env full
    echo "==> Build succeeded and environment refreshed (${SEMANTIC_AMR_WS})."
  fi
  return "$rc"
}

# Open the latest mini_bot FreeCAD assembly (.FCStd) directly in FreeCAD.
# Usage: open_cad [optional/path/to/file.FCStd]
open_cad() {
  local target="${1:-}"
  if [[ -z "$target" ]]; then
    if [[ -f "${SEMANTIC_AMR_WS}/cad/mini_bot_assembly.FCStd" ]]; then
      target="${SEMANTIC_AMR_WS}/cad/mini_bot_assembly.FCStd"
    else
      target="$(ls -1t "${SEMANTIC_AMR_WS}"/cad/*mini_bot*.FCStd "${SEMANTIC_AMR_WS}"/cad/*.FCStd 2>/dev/null | head -n 1 || true)"
    fi
  fi
  if [[ -z "$target" || ! -f "$target" ]]; then
    echo "ERROR: No FreeCAD .FCStd file found under ${SEMANTIC_AMR_WS}/cad" >&2
    return 1
  fi

  if command -v freecad >/dev/null 2>&1; then
    nohup freecad "$target" >/dev/null 2>&1 &
  elif command -v FreeCAD >/dev/null 2>&1; then
    nohup FreeCAD "$target" >/dev/null 2>&1 &
  elif command -v flatpak >/dev/null 2>&1 && flatpak info org.freecad.FreeCAD >/dev/null 2>&1; then
    nohup flatpak run org.freecad.FreeCAD "$target" >/dev/null 2>&1 &
  elif command -v flatpak >/dev/null 2>&1 && flatpak info org.freecadweb.FreeCAD >/dev/null 2>&1; then
    nohup flatpak run org.freecadweb.FreeCAD "$target" >/dev/null 2>&1 &
  elif [[ -d "/Applications/FreeCAD.app" ]] && command -v open >/dev/null 2>&1; then
    open -a FreeCAD "$target"
  else
    echo "ERROR: FreeCAD GUI binary not found." >&2
    echo "Install FreeCAD (e.g. 'sudo apt install freecad' or Flatpak org.freecad.FreeCAD)," >&2
    echo "or open on Windows using: scripts\\open_cad.bat" >&2
    return 1
  fi
  echo "==> Opening FreeCAD: ${target}"
}

amr_help() {
  cat <<EOF
semantic-amr-ros2-humble quick-mode shortcuts (WS: ${SEMANTIC_AMR_WS})

  amr_env            Reset AMENT/CMAKE/COLCON/PYTHONPATH, source Humble + ws, set CycloneDDS
  sim_up [args]      Full sim (Gazebo GUI + RViz2 + SLAM + Nav2 + perception + fault_monitor)
  gz_sim [args]      Gazebo Classic GUI + robot spawn + ros2_control only
  sim_headless       Full stack headless (no Gazebo GUI, no RViz2)
  rviz_up [real]     RViz2 with view_bot.rviz (/bot_1 TF remaps; pass 'real' for live robot)
  go_to "label" [c]  Send ResolveSemanticGoal (default min_confidence: 0.3)
  sim_kill           Cleanly stop stray Gazebo, RViz2, Nav2, SLAM, and ROS 2 processes
  ws_build [pkg...]  Isolated colcon Release build (--symlink-install) + re-source install/
  open_cad [file]    Open cad/mini_bot_assembly.FCStd (or latest .FCStd) in FreeCAD
EOF
}

# Support direct execution: ./scripts/env_shortcuts.sh <command> [args...]
if [[ "${BASH_SOURCE[0]:-}" == "${0}" ]]; then
  set -euo pipefail
  if [[ "$#" -lt 1 ]]; then
    amr_help
    exit 0
  fi
  cmd="$1"
  shift
  case "$cmd" in
    amr_env|sim_up|gz_sim|sim_headless|rviz_up|go_to|sim_kill|ws_build|open_cad|amr_help)
      "$cmd" "$@"
      ;;
    *)
      echo "Unknown shortcut: ${cmd}" >&2
      amr_help >&2
      exit 2
      ;;
  esac
fi
