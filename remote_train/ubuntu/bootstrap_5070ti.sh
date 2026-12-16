#!/usr/bin/env bash
set -euo pipefail

# ==============================================================================
# bootstrap_5070ti.sh — Ubuntu 24.04 (RTX 5070 Ti) 远程训练节点幂等初始化与体检脚本
#
# 功能：
#   1. 检查系统版本、RTX 5070 Ti 驱动 (nvidia-smi)、磁盘空间与端口状态；
#   2. 配置无人值守防休眠（防止通宵训练/远程断联）；
#   3. 安装并启动 OpenSSH Server（配置保活，支持幂等写入公钥与安全加固防自锁）；
#   4. 检测 Gullix / Tailscale 跨网通道与 zzz-train 服务状态；
#   5. （可选 --with-conda）创建/校验 train5070_yolo (Py3.11 + PyTorch CUDA 12.8 Blackwell)。
#
# 用法示例：
#   bash remote_train/ubuntu/bootstrap_5070ti.sh --check-only
#   bash remote_train/ubuntu/bootstrap_5070ti.sh --with-conda
#   bash remote_train/ubuntu/bootstrap_5070ti.sh --add-pubkey "ssh-ed25519 AAAA... laptop" --harden-ssh
# ==============================================================================

CHECK_ONLY=0
WITH_CONDA=0
SKIP_SLEEP_MASK=0
HARDEN_SSH=0
INSTALL_TAILSCALE=0
ADD_PUBKEY=""
ENV_NAME="train5070_yolo"

usage() {
  cat <<'EOF'
Usage: bootstrap_5070ti.sh [OPTIONS]

Options:
  --check-only              只读体检，不做任何系统改动
  --with-conda              创建或校验 Conda 环境 train5070_yolo (PyTorch CUDA 12.8 + YOLO11)
  --env-name <name>         指定要创建的 Conda 环境名 (默认: train5070_yolo)
  --add-pubkey "<key>"      将笔记本 SSH 公钥安全写入当前用户 ~/.ssh/authorized_keys（自动去重）
  --harden-ssh              加固 SSH（禁止 root 登录与密码登录；若未检测到有效公钥则拒绝关闭密码登录）
  --skip-sleep-mask         跳过禁用系统自动休眠
  --install-tailscale       可选：顺带安装 Tailscale（若优先用 Gullix 可不加此项）
  -h, --help                显示帮助信息
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --check-only)
      CHECK_ONLY=1
      shift
      ;;
    --with-conda)
      WITH_CONDA=1
      shift
      ;;
    --env-name)
      ENV_NAME="${2:?--env-name requires a value}"
      shift 2
      ;;
    --add-pubkey)
      ADD_PUBKEY="${2:?--add-pubkey requires a public key string}"
      shift 2
      ;;
    --harden-ssh)
      HARDEN_SSH=1
      shift
      ;;
    --skip-sleep-mask)
      SKIP_SLEEP_MASK=1
      shift
      ;;
    --install-tailscale)
      INSTALL_TAILSCALE=1
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "[ERROR] 未知参数: $1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

TARGET_USER="${SUDO_USER:-$(id -un)}"
TARGET_HOME="$(getent passwd "${TARGET_USER}" | cut -d: -f6)"
if [[ -z "${TARGET_HOME}" || ! -d "${TARGET_HOME}" ]]; then
  echo "[ERROR] 无法解析用户 ${TARGET_USER} 的主目录。" >&2
  exit 1
fi

run_root() {
  if [[ "$(id -u)" -eq 0 ]]; then
    "$@"
  else
    sudo "$@"
  fi
}

run_as_user() {
  if [[ "$(id -u)" -eq 0 && "${TARGET_USER}" != "root" ]]; then
    sudo -u "${TARGET_USER}" -H "$@"
  else
    "$@"
  fi
}

log_section() {
  echo ""
  echo "============================================================"
  echo "  $1"
  echo "============================================================"
}

log_ok()   { echo "[OK]   $1"; }
log_info() { echo "[INFO] $1"; }
log_warn() { echo "[WARN] $1"; }
log_err()  { echo "[ERR]  $1" >&2; }

find_conda_bin() {
  if command -v conda >/dev/null 2>&1; then
    command -v conda
    return 0
  fi
  local candidates=(
    "${TARGET_HOME}/miniconda3/bin/conda"
    "${TARGET_HOME}/miniforge3/bin/conda"
    "${TARGET_HOME}/anaconda3/bin/conda"
    "/opt/conda/bin/conda"
  )
  for c in "${candidates[@]}"; do
    if [[ -x "${c}" ]]; then
      echo "${c}"
      return 0
    fi
  done
  return 1
}

has_valid_authorized_key() {
  local auth_file="${TARGET_HOME}/.ssh/authorized_keys"
  [[ -f "${auth_file}" ]] && grep -Eq '^(ssh-ed25519|ssh-rsa|ecdsa-sha2-nistp(256|384|521)|sk-ssh-ed25519@openssh\.com) ' "${auth_file}"
}

# ------------------------------------------------------------------------------
# 1. 系统与 RTX 5070 Ti 驱动体检
# ------------------------------------------------------------------------------
log_section "1/6 系统与 GPU 驱动体检"

if [[ -f /etc/os-release ]]; then
  # shellcheck disable=SC1091
  source /etc/os-release
  log_info "OS: ${PRETTY_NAME:-unknown} | Kernel: $(uname -r) | User: ${TARGET_USER}"
fi

if command -v nvidia-smi >/dev/null 2>&1; then
  GPU_SUMMARY="$(nvidia-smi --query-gpu=name,driver_version,memory.total --format=csv,noheader 2>/dev/null || true)"
  if [[ -n "${GPU_SUMMARY}" ]]; then
    log_ok "NVIDIA GPU 就绪: ${GPU_SUMMARY}"
  else
    log_warn "检测到 nvidia-smi，但未能读取 GPU 列表，请检查驱动状态。"
  fi
else
  log_warn "未找到 nvidia-smi，请确认 NVIDIA 驱动已正确安装。"
fi

DISK_FREE="$(df -h "${TARGET_HOME}" | awk 'NR==2 {print $4 " 可用 / 总计 " $2 " (" $5 " 已用)"}')"
log_info "磁盘空间 (${TARGET_HOME}): ${DISK_FREE}"

# ------------------------------------------------------------------------------
# 2. 防休眠配置（无人值守通宵训练必需）
# ------------------------------------------------------------------------------
log_section "2/6 防休眠配置"

SLEEP_STATE="$(systemctl is-enabled sleep.target 2>/dev/null || true)"
if [[ "${SLEEP_STATE}" == "masked" ]]; then
  log_ok "系统已禁用自动休眠 (sleep.target=masked)"
elif [[ "${CHECK_ONLY}" -eq 1 || "${SKIP_SLEEP_MASK}" -eq 1 ]]; then
  log_warn "系统尚未禁用自动休眠 (sleep.target=${SLEEP_STATE:-active})；建议移除 --skip-sleep-mask 执行防休眠。"
else
  log_info "正在禁用自动休眠/挂起..."
  run_root systemctl mask sleep.target suspend.target hibernate.target hybrid-sleep.target
  log_ok "已禁用 sleep/suspend/hibernate/hybrid-sleep"
fi

# ------------------------------------------------------------------------------
# 3. OpenSSH Server 安装、公钥授权与安全加固
# ------------------------------------------------------------------------------
log_section "3/6 OpenSSH Server 配置"

if [[ "${CHECK_ONLY}" -eq 0 ]]; then
  if ! dpkg -s openssh-server >/dev/null 2>&1; then
    log_info "正在安装 openssh-server 与基础工具..."
    run_root apt-get update -y
    run_root apt-get install -y openssh-server curl ca-certificates git
  else
    log_ok "openssh-server 已安装"
  fi
  run_root systemctl enable --now ssh >/dev/null 2>&1 || run_root systemctl enable --now sshd >/dev/null 2>&1 || true
fi

if systemctl is-active --quiet ssh 2>/dev/null || systemctl is-active --quiet sshd 2>/dev/null; then
  log_ok "SSH 服务运行中 (port 22)"
else
  log_warn "SSH 服务未运行！请运行不带 --check-only 的脚本安装并启动 openssh-server。"
fi

# 幂等写入公钥
if [[ -n "${ADD_PUBKEY}" ]]; then
  if [[ "${CHECK_ONLY}" -eq 1 ]]; then
    log_info "[check-only] 跳过写入公钥。"
  else
    if ! printf '%s\n' "${ADD_PUBKEY}" | grep -Eq '^(ssh-ed25519|ssh-rsa|ecdsa-sha2-nistp(256|384|521)|sk-ssh-ed25519@openssh\.com) '; then
      log_err "--add-pubkey 参数格式无效，应以 ssh-ed25519 或 ssh-rsa 开头。"
      exit 1
    fi
    SSH_DIR="${TARGET_HOME}/.ssh"
    AUTH_FILE="${SSH_DIR}/authorized_keys"
    run_as_user mkdir -p "${SSH_DIR}"
    run_as_user touch "${AUTH_FILE}"
    run_as_user chmod 700 "${SSH_DIR}"
    run_as_user chmod 600 "${AUTH_FILE}"
    if grep -Fqx "${ADD_PUBKEY}" "${AUTH_FILE}"; then
      log_ok "该公钥已存在于 ${AUTH_FILE}（幂等跳过）"
    else
      printf '%s\n' "${ADD_PUBKEY}" | run_as_user tee -a "${AUTH_FILE}" >/dev/null
      log_ok "已将公钥追加到 ${AUTH_FILE}"
    fi
  fi
fi

# SSH 保活与可选安全加固（带 sshd -t 校验和防自锁回滚）
SSHD_DROPIN="/etc/ssh/sshd_config.d/99-robotic-remote.conf"
if [[ "${CHECK_ONLY}" -eq 0 ]]; then
  PASS_AUTH_LINE="PasswordAuthentication yes"
  if [[ "${HARDEN_SSH}" -eq 1 ]]; then
    if has_valid_authorized_key; then
      PASS_AUTH_LINE="PasswordAuthentication no"
      log_ok "已检测到有效 authorized_keys，将启用纯密钥认证 (PasswordAuthentication no)"
    else
      log_err "安全保护拦截：未在 ${TARGET_HOME}/.ssh/authorized_keys 中检测到有效公钥，拒绝关闭密码登录以防自锁！"
      log_err "请先用 --add-pubkey \"...\" 导入笔记本公钥并验证密钥登录成功，再执行 --harden-ssh。"
      exit 1
    fi
  fi

  TMP_CONF="$(mktemp)"
  cat > "${TMP_CONF}" <<EOF
# Managed by C:/Robotic/remote_train/ubuntu/bootstrap_5070ti.sh
PubkeyAuthentication yes
PermitRootLogin no
${PASS_AUTH_LINE}
ClientAliveInterval 30
ClientAliveCountMax 3
TCPKeepAlive yes
AllowTcpForwarding yes
EOF

  BACKUP_CONF=""
  if [[ -f "${SSHD_DROPIN}" ]]; then
    BACKUP_CONF="$(mktemp)"
    cp "${SSHD_DROPIN}" "${BACKUP_CONF}"
  fi

  run_root mkdir -p /etc/ssh/sshd_config.d
  run_root cp "${TMP_CONF}" "${SSHD_DROPIN}"
  run_root chmod 644 "${SSHD_DROPIN}"
  rm -f "${TMP_CONF}"

  if run_root sshd -t; then
    run_root systemctl reload ssh 2>/dev/null || run_root systemctl reload sshd 2>/dev/null || true
    log_ok "SSH 配置校验通过并已重载 (${SSHD_DROPIN})"
  else
    log_err "sshd -t 校验失败，正在自动回滚配置！"
    if [[ -n "${BACKUP_CONF}" ]]; then
      run_root cp "${BACKUP_CONF}" "${SSHD_DROPIN}"
    else
      run_root rm -f "${SSHD_DROPIN}"
    fi
    rm -f "${BACKUP_CONF:-}"
    exit 1
  fi
  rm -f "${BACKUP_CONF:-}"
fi

if has_valid_authorized_key; then
  log_ok "已配置 SSH 公钥免密登录 (${TARGET_HOME}/.ssh/authorized_keys)"
else
  log_info "尚未导入 SSH 公钥（可先用密码登录，或运行本脚本 --add-pubkey 导入笔记本公钥）"
fi

# ------------------------------------------------------------------------------
# 4. 跨网通道检测（Gullix 优先 / Tailscale 备选）
# ------------------------------------------------------------------------------
log_section "4/6 跨网通道检测 (Gullix / Tailscale)"

GULLIX_ACTIVE=0
TARGET_UID="$(id -u "${TARGET_USER}")"
if systemctl is-active --quiet gullix-core.service 2>/dev/null; then
  log_ok "Gullix 系统级节点服务运行中 (gullix-core.service)"
  GULLIX_ACTIVE=1
elif run_as_user env "XDG_RUNTIME_DIR=/run/user/${TARGET_UID}" systemctl --user is-active --quiet gullix-core.service 2>/dev/null; then
  log_ok "Gullix 桌面用户级服务运行中 (user gullix-core.service)"
  GULLIX_ACTIVE=1
elif pgrep -x gullix-core >/dev/null 2>&1; then
  log_ok "Gullix 桌面内置核心运行中 (gullix-core 进程活跃)"
  GULLIX_ACTIVE=1
elif command -v gullix >/dev/null 2>&1 || command -v gullix-tui >/dev/null 2>&1; then
  log_warn "已安装 Gullix，但 gullix-core.service 当前未处于 active 状态。"
else
  log_info "未检测到 Gullix。推荐从 https://2t2t.top/download.html 或 GitHub Releases 下载 Ubuntu .deb 安装。"
  log_info "  - 有桌面环境: sudo apt install ./Gullix-<ver>-linux-amd64.deb"
  log_info "  - 无头常驻/TUN: sudo apt install ./Gullix-node-<ver>-linux-amd64.deb"
fi

if [[ "${INSTALL_TAILSCALE}" -eq 1 && "${CHECK_ONLY}" -eq 0 ]]; then
  if ! command -v tailscale >/dev/null 2>&1; then
    log_info "正在安装 Tailscale..."
    curl -fsSL https://tailscale.com/install.sh | sh
  fi
  log_info "请运行: sudo tailscale up"
fi

if command -v tailscale >/dev/null 2>&1; then
  TS_IP="$(tailscale ip -4 2>/dev/null | head -n1 || true)"
  if [[ -n "${TS_IP}" ]]; then
    log_ok "Tailscale 已连通: ${TS_IP}"
  else
    log_warn "已安装 Tailscale 但尚未登录（运行 sudo tailscale up）。"
  fi
else
  if [[ "${GULLIX_ACTIVE}" -eq 0 ]]; then
    log_info "未检测到 Tailscale（备选方案：传 --install-tailscale 可一键安装）。"
  fi
fi

# ------------------------------------------------------------------------------
# 5. zzz-train 服务端与端口监听体检
# ------------------------------------------------------------------------------
log_section "5/6 zzz-train 服务端与监听端口"

if systemctl is-active --quiet zzz-train.service 2>/dev/null; then
  log_ok "zzz-train.service 运行中"
else
  log_info "zzz-train.service 尚未部署或未启动（SSH 连通后，可在 Windows 一键运行 deploy_zzz_via_ssh.ps1 部署）。"
fi

if command -v ss >/dev/null 2>&1; then
  log_info "当前 22 (SSH) 与 8765 (zzz-train) 监听状态："
  ss -tlnH '( sport = :22 or sport = :8765 )' 2>/dev/null | sed 's/^/       /' || true
fi

# ------------------------------------------------------------------------------
# 6. Conda 与 RTX 5070 Ti (CUDA 12.8 Blackwell) YOLO 训练环境
# ------------------------------------------------------------------------------
log_section "6/6 Conda 与 ${ENV_NAME} 训练环境"

CONDA_BIN="$(find_conda_bin || true)"
if [[ -z "${CONDA_BIN}" ]]; then
  log_warn "未检测到 Conda（已检索 PATH、~/miniconda3、~/miniforge3、~/anaconda3、/opt/conda）。"
  log_info "推荐安装 Miniforge (纯开源无商业协议限制):"
  log_info "  curl -fsSL https://github.com/conda-forge/miniforge/releases/latest/download/Miniforge3-Linux-x86_64.sh -o /tmp/miniforge.sh"
  log_info "  bash /tmp/miniforge.sh -b -p \"\$HOME/miniforge3\" && \"\$HOME/miniforge3/bin/conda\" init bash"
else
  log_ok "检测到 Conda: ${CONDA_BIN}"
  CONDA_BASE="$(cd "$(dirname "${CONDA_BIN}")/.." && pwd)"
  resolve_conda_env_dir() {
    local found
    found="$(run_as_user "${CONDA_BIN}" env list 2>/dev/null | awk -v name="${ENV_NAME}" '$1 == name {print $NF; exit}')"
    if [[ -n "${found}" && -d "${found}" ]]; then
      echo "${found}"
    else
      echo "${CONDA_BASE}/envs/${ENV_NAME}"
    fi
  }
  ENV_DIR="$(resolve_conda_env_dir)"
  ENV_PYTHON="${ENV_DIR}/bin/python"

  if [[ "${WITH_CONDA}" -eq 1 && "${CHECK_ONLY}" -eq 0 ]]; then
    if [[ ! -x "${ENV_PYTHON}" ]]; then
      log_info "正在创建 Conda 环境 ${ENV_NAME} (Python 3.11)..."
      run_as_user "${CONDA_BIN}" create -n "${ENV_NAME}" python=3.11 -y
      ENV_DIR="$(resolve_conda_env_dir)"
      ENV_PYTHON="${ENV_DIR}/bin/python"
    else
      log_ok "Conda 环境 ${ENV_NAME} 已存在 (${ENV_DIR})，校验/补齐核心依赖..."
    fi
    log_info "正在安装 PyTorch CUDA 12.8 (适配 RTX 5070 Ti Blackwell sm_120)..."
    run_as_user "${ENV_DIR}/bin/pip" install --upgrade pip
    run_as_user "${ENV_DIR}/bin/pip" install torch torchvision torchaudio --index-url https://download.pytorch.org/whl/cu128
    run_as_user "${ENV_DIR}/bin/pip" install ultralytics onnx onnxslim onnxruntime pyyaml opencv-python tensorboard
  fi

  if [[ -x "${ENV_PYTHON}" ]]; then
    log_info "正在验证 ${ENV_NAME} 的 PyTorch + RTX 5070 Ti 真实 CUDA 内核计算..."
    if run_as_user "${ENV_PYTHON}" -c "
import torch, ultralytics
assert torch.cuda.is_available(), 'CUDA unavailable'
x = torch.randn(64, 64, device='cuda')
y = (x @ x).sum().item()
print(f'torch={torch.__version__} cuda={torch.version.cuda} gpu={torch.cuda.get_device_name(0)} ultralytics={ultralytics.__version__} matmul_ok={y:.2f}')
"; then
      log_ok "RTX 5070 Ti Blackwell CUDA 真实算子自检通过！"
    else
      log_err "${ENV_NAME} CUDA 算子自检失败（RTX 5070 Ti 必须使用 PyTorch cu128 及以上版本）！"
      exit 1
    fi
  else
    log_info "尚未创建 ${ENV_NAME}；加上 --with-conda 即可一键创建并验证。"
  fi
fi

echo ""
echo "============================================================"
echo "  完成！下一步操作提示："
echo "  1. 在 Ubuntu 和 Windows 两端安装并登录 Gullix（推荐服务共享模式）："
echo "     - Ubuntu 发布本机 TCP 服务: ssh (127.0.0.1:22) 和 zzz-train (127.0.0.1:8765)"
echo "     - Windows 映射到本机回环:   127.0.0.1:2222 -> ssh,  127.0.0.1:8765 -> zzz-train"
echo "  2. 在 Windows 笔记本运行: remote_train/scripts/setup_ssh_client.ps1"
echo "  3. SSH 连通后，在 Windows 运行: remote_train/scripts/deploy_zzz_via_ssh.ps1 -BindLoopback"
echo "============================================================"
