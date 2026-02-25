#!/usr/bin/env bash
set -euo pipefail

CONTAINER_NAME="${GELLO_CONTAINER_NAME:-}"
DEFAULT_CONTAINER_NAME="devcontainer-gello-ros2-run"
ROS_WS="${GELLO_ROS_WS:-/workspace/ros2}"
STATE_DIR="${GELLO_STACK_STATE_DIR:-/tmp/gello_fr3_stack}"
LOG_DIR="${STATE_DIR}/logs"

ROBOT_CONFIG="${GELLO_ROBOT_CONFIG:-fr3_robot_192_168_1_11.yaml}"
GELLO_CONFIG="${GELLO_GELLO_CONFIG:-franka_gello_single_local.yaml}"
GRIPPER_CONFIG="${GELLO_GRIPPER_CONFIG:-example_fr3_config_franka_hand.yaml}"
CALIBRATION_TIMEOUT_S="${GELLO_CALIBRATION_TIMEOUT_S:-45}"
CALIBRATION_RETRIES="${GELLO_CALIBRATION_RETRIES:-2}"
AUTO_BUILD_WORKSPACE="${GELLO_AUTO_BUILD_WORKSPACE:-1}"
ROS_SETUP_BASH=""

ARM_PATTERN="ros2 launch franka_fr3_arm_controllers franka_fr3_arm_controllers.launch.py"
GELLO_PATTERN="ros2 launch franka_gello_state_publisher main.launch.py"
GRIPPER_PATTERN="ros2 launch franka_gripper_manager franka_gripper_client.launch.py"

COMPONENTS=(arm gello gripper)

usage() {
  cat <<USAGE
Usage: scripts/fr3_stack.sh <command> [options]

Commands:
  up [--skip-calibration]  Start container + teleop stack (and calibrate by default)
  calibrate                Run joint calibration service (also calibrates trigger midpoint)
  status                   Show container and component status
  logs [arm|gello|gripper|all]
                           Show recent logs from stack components
  down [--stop-container]  Stop stack; optionally stop container too
  down-all                 Stop stack and container
  restart [--skip-calibration]
                           Down + up

Environment overrides:
  GELLO_CONTAINER_NAME     (optional, auto-detected if omitted)
  GELLO_ROS_WS             (default: /workspace/ros2)
  GELLO_ROBOT_CONFIG       (default: fr3_robot_192_168_1_11.yaml)
  GELLO_GELLO_CONFIG       (default: franka_gello_single_local.yaml)
  GELLO_GRIPPER_CONFIG     (default: example_fr3_config_franka_hand.yaml)
  GELLO_CALIBRATION_TIMEOUT_S (default: 45)
  GELLO_CALIBRATION_RETRIES   (default: 2)
  GELLO_AUTO_BUILD_WORKSPACE  (default: 1; auto-build workspace if setup.bash is missing)
USAGE
}

log() {
  echo "[fr3-stack] $*"
}

warn() {
  echo "[fr3-stack] WARN: $*" >&2
}

fail() {
  echo "[fr3-stack] ERROR: $*" >&2
  exit 1
}

ensure_xauth_mount_path() {
  local xauth_path="/tmp/.docker.xauth"

  # The devcontainer bind uses /tmp/.docker.xauth as a file mount source.
  # If this path is a directory, docker start fails with an OCI mount error.
  if [[ -d "${xauth_path}" ]]; then
    warn "${xauth_path} is a directory; converting it to a file for docker bind mount compatibility."
    if ! rmdir "${xauth_path}" 2>/dev/null; then
      if command -v sudo >/dev/null 2>&1; then
        sudo rmdir "${xauth_path}" 2>/dev/null || true
      fi
    fi
  fi

  if [[ -e "${xauth_path}" && ! -f "${xauth_path}" ]]; then
    fail "${xauth_path} exists but is not a regular file. Fix manually: sudo rm -rf ${xauth_path} && touch ${xauth_path} && chmod 600 ${xauth_path}"
  fi

  if [[ ! -e "${xauth_path}" ]]; then
    if ! touch "${xauth_path}" 2>/dev/null; then
      if command -v sudo >/dev/null 2>&1; then
        sudo touch "${xauth_path}" || true
      fi
    fi
  fi

  if [[ ! -f "${xauth_path}" ]]; then
    fail "Unable to create ${xauth_path} as a file. Fix manually: sudo rm -rf ${xauth_path} && touch ${xauth_path} && chmod 600 ${xauth_path}"
  fi

  chmod 600 "${xauth_path}" 2>/dev/null || true
}

resolve_container_name() {
  if [[ -n "${CONTAINER_NAME}" ]]; then
    return
  fi

  if docker ps -a --format '{{.Names}}' | grep -Fxq "${DEFAULT_CONTAINER_NAME}"; then
    CONTAINER_NAME="${DEFAULT_CONTAINER_NAME}"
    return
  fi

  mapfile -t running_candidates < <(docker ps --filter "label=com.docker.compose.service=gello-ros2" --format '{{.Names}}')
  mapfile -t all_candidates < <(docker ps -a --filter "label=com.docker.compose.service=gello-ros2" --format '{{.Names}}')

  if [[ "${#running_candidates[@]}" -eq 1 ]]; then
    CONTAINER_NAME="${running_candidates[0]}"
    log "Auto-detected container ${CONTAINER_NAME}"
    return
  fi

  if [[ "${#running_candidates[@]}" -gt 1 ]]; then
    fail "Multiple running gello-ros2 containers found: ${running_candidates[*]}. Set GELLO_CONTAINER_NAME."
  fi

  if [[ "${#all_candidates[@]}" -eq 1 ]]; then
    CONTAINER_NAME="${all_candidates[0]}"
    log "Auto-detected container ${CONTAINER_NAME}"
    return
  fi

  if [[ "${#all_candidates[@]}" -gt 1 ]]; then
    fail "Multiple gello-ros2 containers found: ${all_candidates[*]}. Set GELLO_CONTAINER_NAME."
  fi

  CONTAINER_NAME="${DEFAULT_CONTAINER_NAME}"
}

container_exists() {
  resolve_container_name
  docker ps -a --format '{{.Names}}' | grep -Fxq "${CONTAINER_NAME}"
}

container_running() {
  resolve_container_name
  docker ps --format '{{.Names}}' | grep -Fxq "${CONTAINER_NAME}"
}

exec_in_container() {
  resolve_container_name
  docker exec "${CONTAINER_NAME}" bash -lc "$1"
}

detect_ros_setup_bash() {
  exec_in_container "
if [ -f '${ROS_WS}/install/setup.bash' ]; then
  echo '${ROS_WS}/install/setup.bash'
elif [ -f '${ROS_WS}/install_user/setup.bash' ]; then
  echo '${ROS_WS}/install_user/setup.bash'
fi
"
}

ensure_ros_workspace_setup() {
  if [[ -n "${ROS_SETUP_BASH}" ]]; then
    return
  fi

  local setup_file
  setup_file="$(detect_ros_setup_bash || true)"
  if [[ -n "${setup_file}" ]]; then
    ROS_SETUP_BASH="${setup_file}"
    return
  fi

  if [[ "${AUTO_BUILD_WORKSPACE}" != "1" ]]; then
    fail "ROS workspace setup not found in ${ROS_WS}/install or ${ROS_WS}/install_user. Build workspace first (colcon build) or set GELLO_AUTO_BUILD_WORKSPACE=1."
  fi

  log "ROS workspace setup not found. Building workspace inside container..."
  exec_in_container "
set -e
source /opt/ros/humble/setup.bash
cd '${ROS_WS}'
colcon build --symlink-install
"

  setup_file="$(detect_ros_setup_bash || true)"
  if [[ -z "${setup_file}" ]]; then
    fail "Workspace build finished but setup.bash still missing in ${ROS_WS}/install and ${ROS_WS}/install_user."
  fi
  ROS_SETUP_BASH="${setup_file}"
  log "Using ROS workspace setup: ${ROS_SETUP_BASH}"
}

ensure_container_running() {
  if container_running; then
    return
  fi

  ensure_xauth_mount_path

  if container_exists; then
    log "Starting container ${CONTAINER_NAME}"
    docker start "${CONTAINER_NAME}" >/dev/null
    return
  fi

  fail "Container ${CONTAINER_NAME} not found. Open ros2/ in VS Code and 'Reopen in Container' first."
}

component_is_running() {
  local name="$1"
  exec_in_container "[ -f '${STATE_DIR}/${name}.pid' ] && kill -0 \$(cat '${STATE_DIR}/${name}.pid') 2>/dev/null"
}

start_component() {
  local name="$1"
  shift
  local launch_cmd="$*"
  ensure_ros_workspace_setup

  exec_in_container "
mkdir -p '${LOG_DIR}'
if [ -f '${STATE_DIR}/${name}.pid' ] && kill -0 \$(cat '${STATE_DIR}/${name}.pid') 2>/dev/null; then
  exit 0
fi
source /opt/ros/humble/setup.bash
source '${ROS_SETUP_BASH}'
cd '${ROS_WS}'
nohup ${launch_cmd} > '${LOG_DIR}/${name}.log' 2>&1 &
echo \$! > '${STATE_DIR}/${name}.pid'
"

  local pid
  pid="$(exec_in_container "cat '${STATE_DIR}/${name}.pid'")"
  log "Started ${name} (pid ${pid})"
}

stop_component() {
  local name="$1"

  exec_in_container "
if [ -f '${STATE_DIR}/${name}.pid' ]; then
  pid=\$(cat '${STATE_DIR}/${name}.pid')
  if kill -0 \${pid} 2>/dev/null; then
    kill \${pid} 2>/dev/null || true
    for _ in \$(seq 1 20); do
      if kill -0 \${pid} 2>/dev/null; then
        sleep 0.2
      else
        break
      fi
    done
    kill -9 \${pid} 2>/dev/null || true
  fi
  rm -f '${STATE_DIR}/${name}.pid'
fi
"
}

cleanup_orphans() {
  exec_in_container "
pkill -f '[r]os2 launch franka_fr3_arm_controllers franka_fr3_arm_controllers.launch.py' 2>/dev/null || true
pkill -f '[r]os2 launch franka_gello_state_publisher main.launch.py' 2>/dev/null || true
pkill -f '[r]os2 launch franka_gripper_manager franka_gripper_client.launch.py' 2>/dev/null || true
pkill -f '/[w]orkspace/ros2/install(_user)?/franka_gello_state_publisher/lib/franka_gello_state_publisher/gello_publisher' 2>/dev/null || true
pkill -f '/[w]orkspace/ros2/install(_user)?/franka_gripper_manager/lib/franka_gripper_manager/franka_gripper_client' 2>/dev/null || true
pkill -f '/[o]pt/ros/humble/lib/controller_manager/ros2_control_node' 2>/dev/null || true
pkill -f '/[o]pt/ros/humble/franka/franka_gripper/lib/franka_gripper/franka_gripper_node' 2>/dev/null || true
pkill -f '/[o]pt/ros/humble/lib/joint_state_publisher/joint_state_publisher' 2>/dev/null || true
pkill -f '/[o]pt/ros/humble/lib/robot_state_publisher/robot_state_publisher' 2>/dev/null || true
rm -f '${STATE_DIR}'/*.pid 2>/dev/null || true
"
}

wait_for_service() {
  local service_name="$1"
  local timeout_s="$2"
  ensure_ros_workspace_setup

  for _ in $(seq 1 "${timeout_s}"); do
    if exec_in_container "source /opt/ros/humble/setup.bash; source '${ROS_SETUP_BASH}'; ros2 service list | grep -Fxq '${service_name}'"; then
      return 0
    fi
    sleep 1
  done

  return 1
}

run_calibration() {
  ensure_container_running

  local service_name="/joint_impedance_controller/calibrate_gello_offsets"
  if ! wait_for_service "${service_name}" 60; then
    warn "Calibration service ${service_name} not available (is FCI active and stack running?)."
    return 1
  fi

  local attempt=1
  while [[ "${attempt}" -le "${CALIBRATION_RETRIES}" ]]; do
    log "Calling calibration service (attempt ${attempt}/${CALIBRATION_RETRIES}, timeout ${CALIBRATION_TIMEOUT_S}s)..."
    if exec_in_container "source /opt/ros/humble/setup.bash; source '${ROS_SETUP_BASH}'; timeout ${CALIBRATION_TIMEOUT_S}s ros2 service call ${service_name} std_srvs/srv/Trigger '{}'"; then
      log "Calibration request sent."
      return 0
    fi
    warn "Calibration service call attempt ${attempt} failed."
    attempt=$((attempt + 1))
    sleep 2
  done

  warn "Calibration command timed out after ${CALIBRATION_RETRIES} attempts."
  warn "Check arm logs with: ${0} logs arm"
  return 1
}

cmd_status() {
  if container_running; then
    log "Container: ${CONTAINER_NAME} (running)"
  elif container_exists; then
    log "Container: ${CONTAINER_NAME} (stopped)"
    return
  else
    log "Container: ${CONTAINER_NAME} (missing)"
    return
  fi

  for name in "${COMPONENTS[@]}"; do
    if component_is_running "${name}"; then
      local pid
      pid="$(exec_in_container "cat '${STATE_DIR}/${name}.pid'")"
      log "${name}: running (pid ${pid})"
    else
      log "${name}: stopped"
    fi
  done
}

cmd_logs() {
  local target="${1:-all}"
  local items=()

  case "${target}" in
    arm|gello|gripper)
      items=("${target}")
      ;;
    all)
      items=("${COMPONENTS[@]}")
      ;;
    *)
      fail "Unknown log target '${target}'. Use arm|gello|gripper|all."
      ;;
  esac

  ensure_container_running
  for name in "${items[@]}"; do
    log "---- ${name} ----"
    exec_in_container "tail -n 80 '${LOG_DIR}/${name}.log' 2>/dev/null || echo '(no log yet for ${name})'"
  done
}

cmd_down() {
  local stop_container="${1:-0}"

  if ! container_exists; then
    log "Container ${CONTAINER_NAME} does not exist. Nothing to stop."
    return
  fi

  if container_running; then
    log "Stopping stack components..."
    for name in "${COMPONENTS[@]}"; do
      stop_component "${name}"
    done
    cleanup_orphans
    log "Stack stopped."
  else
    log "Container is already stopped."
  fi

  if [[ "${stop_container}" == "1" ]]; then
    if container_running; then
      docker stop "${CONTAINER_NAME}" >/dev/null
      log "Container ${CONTAINER_NAME} stopped."
    else
      log "Container ${CONTAINER_NAME} already stopped."
    fi
  fi
}

cmd_up() {
  local skip_calibration="${1:-0}"

  ensure_container_running

  log "Cleaning stale stack processes..."
  cleanup_orphans

  start_component "arm" \
    "ros2 launch franka_fr3_arm_controllers franka_fr3_arm_controllers.launch.py robot_config_file:=${ROBOT_CONFIG}"
  start_component "gello" \
    "ros2 launch franka_gello_state_publisher main.launch.py config_file:=${GELLO_CONFIG}"
  start_component "gripper" \
    "ros2 launch franka_gripper_manager franka_gripper_client.launch.py config_file:=${GRIPPER_CONFIG}"

  if [[ "${skip_calibration}" == "0" ]]; then
    if ! run_calibration; then
      warn "Stack is up but calibration did not complete. Run: scripts/fr3_stack.sh calibrate"
    fi
  else
    log "Skipping calibration by request."
  fi

  cmd_status
}

cmd_restart() {
  local skip_calibration="${1:-0}"
  cmd_down 0
  cmd_up "${skip_calibration}"
}

main() {
  local cmd="${1:-help}"
  shift || true

  case "${cmd}" in
    up)
      skip=0
      if [[ "${1:-}" == "--skip-calibration" ]]; then
        skip=1
      fi
      cmd_up "${skip}"
      ;;
    calibrate)
      run_calibration
      ;;
    status)
      cmd_status
      ;;
    logs)
      cmd_logs "${1:-all}"
      ;;
    down)
      stop_container=0
      if [[ "${1:-}" == "--stop-container" ]]; then
        stop_container=1
      fi
      cmd_down "${stop_container}"
      ;;
    down-all)
      cmd_down 1
      ;;
    restart)
      skip=0
      if [[ "${1:-}" == "--skip-calibration" ]]; then
        skip=1
      fi
      cmd_restart "${skip}"
      ;;
    help|-h|--help)
      usage
      ;;
    *)
      usage
      fail "Unknown command '${cmd}'"
      ;;
  esac
}

main "$@"
