#!/usr/bin/env bash
# Health check for the whole FR5-VLM-Cobot platform.
# Usage: ./scripts/doctor.sh [--quiet]
set -u
PASS=0; FAIL=0; WARN=0
QUIET=${1:-}
note() { [ "$QUIET" = "--quiet" ] || echo "$@"; }
check() {
  local name="$1"; shift
  if "$@" >/dev/null 2>&1; then
    note "  [PASS] $name"; PASS=$((PASS+1))
  else
    note "  [FAIL] $name"; FAIL=$((FAIL+1))
  fi
}
warn() {
  local name="$1"; shift
  if "$@" >/dev/null 2>&1; then
    note "  [ OK ] $name"
  else
    note "  [WARN] $name"; WARN=$((WARN+1))
  fi
}

note "== Platform =="
check "L4T present" test -f /etc/nv_tegra_release
check "CUDA installed" test -x /usr/local/cuda/bin/nvcc
check "Docker installed" command -v docker
check "nvidia-ctk installed" command -v nvidia-ctk

note "== Network =="
check "eno1 is UP" bash -c "ip link show eno1 | grep -q 'state UP'"
check "eno1 has 192.168.58.5" bash -c "ip -4 addr show eno1 | grep -q 192.168.58.5"
check "WiFi is default route" bash -c "ip route get 8.8.8.8 | grep -q wlP1p1s0"
check "FR5 reachable (192.168.58.2)" ping -c 1 -W 2 192.168.58.2
check "FR5 port 20003 open" bash -c "timeout 2 bash -c 'echo > /dev/tcp/192.168.58.2/20003'"
check "FR5 port 20004 open" bash -c "timeout 2 bash -c 'echo > /dev/tcp/192.168.58.2/20004'"
check "FR5 web UI open (80)" bash -c "timeout 2 bash -c 'echo > /dev/tcp/192.168.58.2/80'"

note "== Camera =="
check "RealSense D435i USB enumerated" bash -c "lsusb | grep -q '8086:0b3a'"
warn "librealsense CLI installed" command -v rs-enumerate-devices

note "== Robot software =="
warn "fairino_client package present" test -d services/fairino_client
warn "URDF present" bash -c "find ros2_ws/src -name 'fairino5*.urdf*' -o -name 'fr5*.urdf*' 2>/dev/null | head -1 | grep -q ."

note "== ROS 2 =="
warn "ROS 2 Humble sourced" bash -c "[ -f /opt/ros/humble/setup.bash ]"
warn "colcon installed" command -v colcon

note "== Power + thermal =="
warn "nvpmodel at mode 0" bash -c "nvpmodel -q 2>/dev/null | tail -1 | grep -q '^0$'"

echo
echo "Summary: $PASS pass, $FAIL fail, $WARN warn"
[ "$FAIL" -eq 0 ]
