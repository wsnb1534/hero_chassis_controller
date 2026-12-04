#!/usr/bin/env bash
# 台架测试：只用 cansend 发控制帧（不启动 rm_hw / 控制器）。
# 对应考核第 2 题；实物操作必须有控制组队员在场，轮子离地。
#
# 用法：
#   ./can_bench_test.sh [CAN接口] [电机ID 1-4] [指令幅值 0-1]
#   ./can_bench_test.sh can0 1 0.1
#
# 说明：C620 控制帧为 0x200（电机 1-4）或 0x1FF（电机 5-8），
#       每个电机占 2 字节，int16 大端，范围 -16384~16384 对应 -20~20A。
set -euo pipefail

IFACE="${1:-can0}"
MOTOR="${2:-1}"
AMPLITUDE="${3:-0.1}"

ZERO_FRAME="200#0000000000000000"

frame_for() {
  local value=$1
  local hex data offset
  hex=$(printf '%04X' $(( value & 0xFFFF )))
  data="0000000000000000"
  offset=$(( 2 * (MOTOR - 1) ))
  data="${data:0:offset}${hex}${data:offset+4}"
  printf '200#%s' "$data"
}

stop_and_exit() {
  cansend "$IFACE" "$ZERO_FRAME" || true
  echo
  echo "已发送零指令，退出。"
  exit 0
}
trap stop_and_exit INT TERM

if ! ip link show "$IFACE" >/dev/null 2>&1; then
  echo "找不到 CAN 接口 $IFACE。先建立接口（1 Mbps）：" >&2
  echo "  sudo ip link set $IFACE type can bitrate 1000000" >&2
  echo "  sudo ip link set $IFACE up" >&2
  exit 1
fi

if ! [[ "$MOTOR" =~ ^[1-4]$ ]]; then
  echo "电机 ID 只能是 1~4（本脚本只处理 0x200 帧）" >&2
  exit 1
fi

AMP_RAW=$(awk -v a="$AMPLITUDE" 'BEGIN { printf "%d", a * 16384 }')

send_for() {
  local value=$1
  local seconds=$2
  local frame
  frame=$(frame_for "$value")
  echo "发送 $frame（电机 $MOTOR，持续 ${seconds}s）"
  local end
  end=$(( $(date +%s%N) + seconds * 1000000000 ))
  while [ "$(date +%s%N)" -lt "$end" ]; do
    cansend "$IFACE" "$frame"
    sleep 0.02
  done
}

echo "接口 $IFACE，电机 ID $MOTOR，幅值 ${AMPLITUDE}（raw ${AMP_RAW}）"
echo "另开终端记录反馈：candump -L $IFACE > candump.log"

send_for "$AMP_RAW" 2
send_for $(( -AMP_RAW )) 2
cansend "$IFACE" "$ZERO_FRAME"
echo "测试结束，已发送零帧。"
