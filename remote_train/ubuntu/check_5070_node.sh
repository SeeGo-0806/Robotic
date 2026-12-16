#!/usr/bin/env bash
set -euo pipefail

# ==============================================================================
# check_5070_node.sh — Ubuntu RTX 5070 (ZZZ) 服务端健康巡检与一键自愈脚本
#
# 用法：
#   bash remote_train/ubuntu/check_5070_node.sh                # 体检（含自动拉起异常停止的 zzz-train）
#   bash remote_train/ubuntu/check_5070_node.sh --restart-zzz  # 强制重启 zzz-train 服务端
#   bash remote_train/ubuntu/check_5070_node.sh --cleanup-tmp  # 清理 /data/zzz-train-storage/tmp 临时分片
# ==============================================================================

RESTART_ZZZ=0
CLEANUP_TMP=0

while [[ $# -gt 0 ]]; do
  case "$1" in
    --restart-zzz) RESTART_ZZZ=1; shift ;;
    --cleanup-tmp) CLEANUP_TMP=1; shift ;;
    -h|--help)
      echo "Usage: $0 [--restart-zzz] [--cleanup-tmp]"
      exit 0
      ;;
    *)
      echo "[ERROR] 未知参数: $1" >&2
      exit 2
      ;;
  esac
done

export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}"
USER_NAME="$(id -un)"

echo "============================================================"
echo "  ZZZ-RTX5070 Ubuntu 节点健康巡检 (${USER_NAME}@$(hostname))"
echo "============================================================"

# 1. GPU 与磁盘
echo "[GPU]  $(nvidia-smi --query-gpu=name,driver_version,temperature.gpu,memory.used,memory.total,utilization.gpu --format=csv,noheader 2>/dev/null || echo 'nvidia-smi unavailable')"
echo "[DISK] $(df -h / /data 2>/dev/null | awk 'NR>1 {printf "%s:%s可用(%s已用)  ", $6, $4, $5}')"

# 2. 防休眠与用户 Linger（决定重启后不登录桌面能否自启）
SLEEP_STATE="$(systemctl is-enabled sleep.target 2>/dev/null || true)"
SLEEP_STATE="${SLEEP_STATE:-unknown}"
LINGER_STATE="$(loginctl show-user "${USER_NAME}" -p Linger --value 2>/dev/null || true)"
LINGER_STATE="${LINGER_STATE:-unknown}"
echo "[SYS]  防休眠(sleep.target)=${SLEEP_STATE} | 免登录常驻(Linger)=${LINGER_STATE}"
if [[ "${LINGER_STATE}" != "yes" ]]; then
  echo "       [提示] 若希望重启 Ubuntu 后无需登录桌面就自动启动 zzz-train，可运行一次:"
  echo "              sudo loginctl enable-linger ${USER_NAME}"
fi

# 3. SSH 与 Gullix / Tailscale
SSH_STATE="$(systemctl is-active ssh 2>/dev/null || systemctl is-active sshd 2>/dev/null || echo inactive)"
GULLIX_PID="$(pgrep -x gullix-core 2>/dev/null | head -n1 || true)"
TS_IP="$(tailscale ip -4 2>/dev/null | head -n1 || true)"
echo "[NET]  ssh=${SSH_STATE} | gullix-core=${GULLIX_PID:-未运行} | tailscale=${TS_IP:-未启用}"

# 4. zzz-train 服务健康检查与自愈
if [[ "${RESTART_ZZZ}" -eq 1 ]]; then
  echo "[ZZZ]  正在重启 zzz-train 用户级服务..."
  systemctl --user restart zzz-train.service
  sleep 2
elif ! systemctl --user is-active --quiet zzz-train.service 2>/dev/null; then
  echo "[ZZZ]  检测到 zzz-train 未运行，尝试自动拉起..."
  systemctl --user start zzz-train.service || true
  sleep 2
fi

ZZZ_STATE="$(systemctl --user is-active zzz-train.service 2>/dev/null || echo inactive)"
echo "[ZZZ]  zzz-train.service=${ZZZ_STATE}"

# 5. 监听端口与本机健康接口
echo "[PORT] 当前 22 与 8765 监听:"
ss -tlnH '( sport = :22 or sport = :8765 )' 2>/dev/null | sed 's/^/       /' || true

if curl -fsS --max-time 3 http://127.0.0.1:8765/api/health >/dev/null 2>&1; then
  echo "[OK]   本机 http://127.0.0.1:8765/api/health 响应正常！"
else
  echo "[WARN] http://127.0.0.1:8765/api/health 无响应，最近日志："
  journalctl --user -u zzz-train.service -n 15 --no-pager 2>/dev/null | sed 's/^/       /' || true
fi

# 6. 可选清理临时分片缓存
if [[ "${CLEANUP_TMP}" -eq 1 ]]; then
  TMP_DIR="/data/zzz-train-storage/tmp"
  if [[ -d "${TMP_DIR}" ]]; then
    find "${TMP_DIR}" -mindepth 1 -maxdepth 1 -mtime +1 -exec rm -rf {} + 2>/dev/null || true
    echo "[OK]   已清理 ${TMP_DIR} 中超过 1 天的临时缓存。"
  fi
fi
