#!/usr/bin/env bash
set -euo pipefail

errors=0

ok() {
  echo "[verify-devcontainer-host] OK: $*"
}

warn() {
  echo "[verify-devcontainer-host] WARN: $*"
}

err() {
  echo "[verify-devcontainer-host] ERROR: $*"
  errors=$((errors + 1))
}

check_cmd() {
  local cmd_name="$1"
  local label="$2"
  if command -v "${cmd_name}" >/dev/null 2>&1; then
    ok "${label}"
  else
    err "${label} is missing"
  fi
}

check_docker_group() {
  local user_name
  user_name="${SUDO_USER:-$USER}"

  if id -nG "${user_name}" | grep -qw docker; then
    ok "user '${user_name}' is in docker group"
  else
    err "user '${user_name}' is not in docker group (run: sudo usermod -aG docker ${user_name})"
  fi
}

check_xauth_mount_path() {
  local xauth_path="/tmp/.docker.xauth"
  if [[ -f "${xauth_path}" ]]; then
    ok "${xauth_path} is a file"
  elif [[ -d "${xauth_path}" ]]; then
    err "${xauth_path} is a directory; expected file (run: sudo rm -rf ${xauth_path} && sudo touch ${xauth_path} && sudo chmod 600 ${xauth_path})"
  else
    err "${xauth_path} does not exist (run: sudo touch ${xauth_path} && sudo chmod 600 ${xauth_path})"
  fi

  if [[ -f "${xauth_path}" ]]; then
    local mode
    mode="$(stat -c '%a' "${xauth_path}")"
    if [[ "${mode}" == "600" ]]; then
      ok "${xauth_path} permissions are 600"
    else
      warn "${xauth_path} permissions are ${mode} (recommended: 600)"
    fi
  fi
}

check_devcontainer_files() {
  local repo_root
  repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
  local dc_dir="${repo_root}/ros2/.devcontainer"

  if [[ -f "${dc_dir}/devcontainer.json" && -f "${dc_dir}/docker-compose.yml" && -f "${dc_dir}/Dockerfile" ]]; then
    ok "devcontainer files found in ${dc_dir}"
  else
    err "devcontainer files missing in ${dc_dir}"
  fi
}

check_docker_daemon_access() {
  if ! command -v docker >/dev/null 2>&1; then
    return
  fi

  if docker info >/dev/null 2>&1; then
    ok "docker daemon reachable without sudo"
  else
    err "cannot access docker daemon (re-login/newgrp docker, or start Docker service)"
  fi
}

main() {
  check_cmd git "git available"
  check_cmd docker "docker available"
  check_cmd code "VS Code CLI (code) available"
  check_docker_daemon_access

  if command -v docker >/dev/null 2>&1; then
    if docker compose version >/dev/null 2>&1; then
      ok "docker compose plugin available"
    else
      err "docker compose plugin missing"
    fi
  fi

  check_docker_group
  check_xauth_mount_path
  check_devcontainer_files

  if [[ "${errors}" -eq 0 ]]; then
    echo
    ok "host is ready for: code ~/gello_software/ros2"
    exit 0
  fi

  echo
  err "host checks failed (${errors} issue(s))"
  exit 1
}

main "$@"
