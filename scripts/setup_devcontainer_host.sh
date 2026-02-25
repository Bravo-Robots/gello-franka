#!/usr/bin/env bash
set -euo pipefail

DOCKER_REPO_CONFIGURED=0

print_usage() {
  cat <<'USAGE'
Usage:
  scripts/setup_devcontainer_host.sh [--skip-docker]

What it does:
  1) Installs host prerequisites: git curl ca-certificates gnupg xauth
  2) Installs Docker Engine + Docker Compose plugin (unless --skip-docker)
  3) Adds current user to docker group
  4) Ensures /tmp/.docker.xauth exists as a file (required by ros2/.devcontainer/docker-compose.yml)

Notes:
  - Ubuntu/Debian only.
  - Run from any directory.
  - You may need to log out/in after group changes.
USAGE
}

log() {
  echo "[setup-devcontainer-host] $*"
}

fail() {
  echo "[setup-devcontainer-host] ERROR: $*" >&2
  exit 1
}

docker_compose_plugin_available() {
  docker compose version >/dev/null 2>&1
}

require_sudo() {
  if ! command -v sudo >/dev/null 2>&1; then
    fail "sudo is required."
  fi
}

ensure_ubuntu_or_debian() {
  if [[ ! -f /etc/os-release ]]; then
    fail "Cannot determine OS (missing /etc/os-release)."
  fi
  # shellcheck disable=SC1091
  source /etc/os-release
  case "${ID:-}" in
    ubuntu|debian)
      ;;
    *)
      fail "Unsupported OS '${ID:-unknown}'. This script supports Ubuntu/Debian."
      ;;
  esac
}

install_host_prereqs() {
  log "Installing host prerequisites..."
  sudo apt-get update
  sudo apt-get install -y git curl ca-certificates gnupg xauth
}

configure_docker_apt_repo() {
  if [[ "${DOCKER_REPO_CONFIGURED}" -eq 1 ]]; then
    return
  fi

  sudo install -m 0755 -d /etc/apt/keyrings
  # shellcheck disable=SC1091
  source /etc/os-release
  local docker_repo
  docker_repo="https://download.docker.com/linux/${ID}"

  if [[ ! -f /etc/apt/keyrings/docker.gpg ]]; then
    curl -fsSL "${docker_repo}/gpg" | \
      sudo gpg --dearmor -o /etc/apt/keyrings/docker.gpg
    sudo chmod a+r /etc/apt/keyrings/docker.gpg
  fi

  echo \
    "deb [arch=$(dpkg --print-architecture) signed-by=/etc/apt/keyrings/docker.gpg] ${docker_repo} \
    ${VERSION_CODENAME} stable" | \
    sudo tee /etc/apt/sources.list.d/docker.list >/dev/null

  DOCKER_REPO_CONFIGURED=1
}

install_docker_engine() {
  local has_docker=0
  local has_compose_plugin=0

  if command -v docker >/dev/null 2>&1; then
    has_docker=1
    if docker_compose_plugin_available; then
      has_compose_plugin=1
    fi
  fi

  if [[ "${has_docker}" -eq 1 && "${has_compose_plugin}" -eq 1 ]]; then
    log "Docker Engine + Compose plugin already installed. Skipping install."
    return
  fi

  log "Installing Docker Engine + Compose plugin..."
  configure_docker_apt_repo
  sudo apt-get update
  sudo apt-get install -y docker-ce docker-ce-cli containerd.io docker-buildx-plugin docker-compose-plugin
}

add_user_to_docker_group() {
  local user_name
  user_name="${SUDO_USER:-$USER}"

  if id -nG "${user_name}" | grep -qw docker; then
    log "User '${user_name}' is already in docker group."
    return
  fi

  log "Adding user '${user_name}' to docker group..."
  sudo usermod -aG docker "${user_name}"
  log "Group updated. Log out/in (or run: newgrp docker) before using docker without sudo."
}

prepare_xauth_mount_path() {
  local xauth_path="/tmp/.docker.xauth"
  log "Preparing ${xauth_path} for devcontainer bind mount..."
  if [[ -d "${xauth_path}" ]]; then
    sudo rm -rf "${xauth_path}"
  fi
  if [[ ! -f "${xauth_path}" ]]; then
    sudo touch "${xauth_path}"
  fi
  sudo chmod 600 "${xauth_path}"
}

print_next_steps() {
  cat <<'NEXT'

Done. Next steps on the new machine:
  1) Clone repo and submodules:
     git clone <YOUR_REPO_URL> ~/gello_software
     cd ~/gello_software
     git submodule update --init --recursive

  2) Open only ros2/ in VS Code:
     code ~/gello_software/ros2

  3) In VS Code:
     Ctrl+Shift+P -> Dev Containers: Reopen in Container

  4) Verify inside container terminal:
     pwd
     ls /workspace/ros2

NEXT
}

main() {
  local skip_docker=0

  while [[ $# -gt 0 ]]; do
    case "$1" in
      --skip-docker)
        skip_docker=1
        ;;
      -h|--help)
        print_usage
        exit 0
        ;;
      *)
        fail "Unknown argument: $1"
        ;;
    esac
    shift
  done

  ensure_ubuntu_or_debian
  require_sudo
  install_host_prereqs
  if [[ "${skip_docker}" -eq 0 ]]; then
    install_docker_engine
    add_user_to_docker_group
  else
    log "Skipping Docker install by request."
  fi
  prepare_xauth_mount_path
  print_next_steps
}

main "$@"
