#!/usr/bin/env bash
set -eo pipefail

usage() {
  cat <<'EOF'
A0509 Virtual 및 실기 RT 실행

  a0509.sh virtual [dsr2 옵션 ...]
  a0509.sh real <제어기 IP> [rt_host:=주소] [gripper_type:=종류] [launch 인자 ...]
  a0509.sh real --show-args
  a0509.sh check [--timeout 5] [--trajectory 파일.json]
  a0509.sh gui [--trajectory 파일.json] [--gripper-type none|ag145|mdpg_1s1]

Virtual은 Docker에서 시작합니다. real은 호스트의 실기 RT 드라이버를 실행합니다.
check는 RT 상태를 읽습니다. gui를 열면 궤적을 선택하고 실기 RT를 점검할 수 있습니다.
실기 ROS 도메인의 기본값은 0입니다. 변경하려면 real, check, gui에 같은
A0509_REAL_DOMAIN_ID 값을 지정하세요.
EOF
}

mode=${1:-help}
case "$mode" in
  help|-h|--help)
    usage
    exit 0
    ;;
  virtual|real|check|gui)
    shift
    ;;
  *)
    printf '알 수 없는 명령 %s\n' "$mode" >&2
    usage >&2
    exit 2
    ;;
esac

workspace=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd -P)

if [[ "$mode" == virtual ]]; then
  cd -- "$workspace"
  export ROBOT_MODEL=a0509 ROBOT_MODE=virtual AUTO_LAUNCH=true
  export LAUNCH_PKG=sdml_a0509_bringup LAUNCH_FILE=a0509_virtual.launch.py
  if [[ -x .venv/bin/dsr2 ]]; then
    exec .venv/bin/dsr2 virtual -d "$@"
  fi
  exec uv run dsr2 virtual -d "$@"
fi

real_domain_id=${A0509_REAL_DOMAIN_ID:-0}
if [[ ! "$real_domain_id" =~ ^(0|[1-9][0-9]{0,2})$ ]] || (( real_domain_id > 232 )); then
  printf 'A0509_REAL_DOMAIN_ID에 0부터 232까지의 정수를 지정하세요.\n' >&2
  exit 2
fi

if [[ "$mode" == real ]]; then
  case "${1:-}" in
    --show-args)
      real_launch_args=(--show-args)
      ;;
    ""|-*|*:=*)
      printf 'real 명령의 첫 인자로 실제 A0509 제어기 IP를 지정하세요.\n' >&2
      usage >&2
      exit 2
      ;;
    *)
      real_launch_args=("real_domain_id:=$real_domain_id" "host:=$1" "${@:2}")
      ;;
  esac
fi

ros_install=/opt/ros/humble
if [[ ! -r "$ros_install/setup.bash" || ! -r "$workspace/install/setup.bash" ]]; then
  printf 'ROS 2 Humble과 빌드된 워크스페이스의 install/setup.bash가 필요합니다.\n' >&2
  exit 1
fi

# ROS 동작을 시작하는 자식 프로세스도 시스템 Python을 먼저 찾도록 한다.
export PATH="/usr/bin:$PATH"
source "$ros_install/setup.bash"
source "$workspace/install/setup.bash"
ros2="$ros_install/bin/ros2"

case "$mode" in
  real)
    exec "$ros2" launch sim_real_gap_getting real_rt.launch.py \
      "${real_launch_args[@]}"
    ;;
  check)
    ROS_DOMAIN_ID="$real_domain_id" exec "$ros2" run sim_real_gap_getting check_real_rt "$@"
    ;;
  gui)
    gui_domain_id=173
    if (( real_domain_id == gui_domain_id )); then
      gui_domain_id=174
    fi
    ROS_DOMAIN_ID="$gui_domain_id" exec "$ros2" run sim_real_gap_getting trajectory_gui \
      "$@" --real-domain-id "$real_domain_id"
    ;;
esac
