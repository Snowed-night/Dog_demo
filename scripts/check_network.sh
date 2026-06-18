#!/usr/bin/env bash
#
# 文件作用：
# 检查当前项目约定的网络接口和核心设备连通性。
#
# 使用边界：
# 这里只做环境诊断，不修改任何网络配置。
#
set -u

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$ROOT_DIR/configs/network/hosts.env"

echo "Network interface:"
ip -brief addr show "$PC_NIC" 2>/dev/null || true
echo "Configured PC IP: $PC_IP"
if [[ -n "${PC_IP_ALT:-}" ]]; then
  echo "Alternate PC IP noted in old docs: $PC_IP_ALT"
fi

echo
echo "Ping devices:"
for item in \
  "Jetson:$JETSON_IP" \
  "Go2Host:$GO2_HOST_IP" \
  "Go2Motion:$GO2_MOTION_IP" \
  "MID360:$MID360_IP"
do
  name="${item%%:*}"
  ip="${item##*:}"
  if ping -c 1 -W 1 "$ip" >/dev/null 2>&1; then
    echo "[OK]   $name $ip"
  else
    echo "[FAIL] $name $ip"
  fi
done
