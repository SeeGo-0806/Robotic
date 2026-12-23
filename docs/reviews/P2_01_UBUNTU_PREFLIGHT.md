# 047 · Ubuntu 24.04 同一 wheel 离线验收准备

2026-12-20 · Codex。**跨平台准备通过，Ubuntu 安装和 Mock 未验证。** 此次只检验交付物、环境判定和验收流程。没有重做 [046 Windows 验收](P2_02_04_CONTROLLER_INTEGRATION.md)，没有启动远端、WSL、虚拟机、容器或任何设备。

## 环境与阻塞

主仓 `C:\Robotic`，HEAD `ba76d199bdb30798d84eef0a91ed869ebe8d0c7d`。本地证据目录 `runtime_logs/p201_046/`。开工时 `before.txt` 206 行，与 046 结束一致。工作树含既有未提交内容，未清理或提交。

- `inventory.txt` 记录 Windows 10.0.22000、当前用户 WSL 注册项 0、Ubuntu 应用 0。只有 wsl.exe，未发现运行中的常见本地虚拟机进程。[远程训练桥接](../../remote_train/README.md) 描述 Ubuntu 24.04.4 训练节点，本机当时未见 2222 监听。未登录，无法证明该节点有可用的隔离环境或缓存。没有把文档、其他发行版或容器当成原生 Ubuntu 证据。
- `runtime_logs/p201_evidence_xzz1bo3u/robot_core-1.0.1-py3-none-any.whl` 与 046 同一文件，SHA-256 `c77b978decc9773a7dac3545d225291f2d69d17a4b77d412a7c790adfc0e7909`。沿用 13 项契约和 046 的依赖版本。`runtime_logs/p201/deps` 仅有 Win AMD64 的 NumPy 2.4.6、SciPy 1.17.1 和 PyYAML 6.0.5。主仓和本机默认 pip wheels 缓存未找到 Linux wheel。`http_cache.txt` 中五个相关 HTTP 缓存包也均为 Windows。未联网下载。
- 可带走的 `robot_core_046_ubuntu_check.zip` 共 7 个文件，含原 wheel、契约、验证程序、环境守卫和依赖清单。**没有 Linux 二进制依赖**。ZIP 摘要 `561e944406a70c1ace58e32fb4b048ab087012a9b3c1bf86752619bacd2ed057`，见 `zip.txt`。不带主仓、硬件配置或用户目录。摘要对应本次归档，重新打包的 ZIP 时间戳可能变化。

## 已通过的检查

[验证器](../../packages/robot_core/tests/verify_ubuntu_wheel.py) 只准备固定版本，禁止重建 wheel。启动新 venv 前检查清单、平台和候选依赖。安装时强制本地二进制包、固定版本、禁用索引与缓存，在新输出目录的独立 consumer 子目录中运行测试。消费者进程不加载主仓路径。只有通过 pip check、独立导入、[原 13 项契约](../../packages/robot_core/tests/wheel_contract.py) 才能输出 ubuntu_userland_mock_pass。

| 证据 | 结果 |
|---|---|
| tests.txt | [8 项测试](../../packages/robot_core/tests/test_ubuntu_wheel.py) 全通过，含模拟 Linux 候选、错误发行版、WSL、容器、缺包、错误版本、清单或内容损坏、安装失败、测试缺项和路径污染。安装命令由替身捕获 |
| check/result.json、run/result.json | 两条入口均返回 2，记录非目标平台与三项缺包，未启动安装 |
| relocated_blocked/result.json | ZIP 校验、解压、从独立目录启动，输出与原目录逐字节相同 |
| rejected/result.json、repeat.txt | 改动副本的契约后返回 1。复用已有目录抛出 FileExistsError，原报告摘要不变 |

## Windows 复现

主仓根运行。`--prepare` 需要 046 原件与 evidence.json，输出目录必须不存在。完整本地检查命令另存 `runtime_logs/p201_046/commands.ps1.txt`，含缓存盘点、打包、迁移和反例。

```powershell
Set-Location C:/Robotic
$py='C:/AGY/Miniconda3/envs/msdk/python.exe'
$t='packages/robot_core/tests'
$out='runtime_logs/u046_'+[guid]::NewGuid().ToString('N')
& $py -I -S -B -X utf8 -m unittest discover -s $t -p test_ubuntu_wheel.py -v
if ($LASTEXITCODE) {throw 'unit'}
& $py -I -S -B -X utf8 "$t/verify_ubuntu_wheel.py" --prepare runtime_logs/p201_evidence_xzz1bo3u --out "$out/kit"
if ($LASTEXITCODE) {throw 'prepare'}
foreach ($mode in '--check','--run') {
    & $py -I -S -B -X utf8 "$out/kit/verify_ubuntu_wheel.py" $mode runtime_logs/p201/deps --out "$out/$($mode.Substring(2))"
    if ($LASTEXITCODE -ne 2) {throw $mode}
}
```

## Ubuntu 现场可复现命令，尚未执行

前提为已有的隔离 Ubuntu 24.04 主机、可创建 venv 且自带 pip 支持 --report 的 Python 3.11 或 3.12，以及可信、只含目标系统和解释器兼容 wheel 的本地目录。依赖版本见包内 requirements.txt。以下示例在归档所在目录执行，按实际缓存设置 WHEELHOUSE。无需源码或开发环境。缺条件时保存阻塞，不修改系统。

```bash
set -eu
: "${WHEELHOUSE:?provide an existing local Linux wheel directory}"
deps=$(realpath "$WHEELHOUSE")
test -d "$deps"
echo '561e944406a70c1ace58e32fb4b048ab087012a9b3c1bf86752619bacd2ed057  robot_core_046_ubuntu_check.zip' | sha256sum -c -
work=$(mktemp -d "$PWD/ubuntu046.XXXXXXXX")
echo "$work"
python3 -I -S -B -m zipfile -e robot_core_046_ubuntu_check.zip "$work/kit"
cd "$work"
cat /etc/os-release > os-release.txt
uname -smr > kernel.txt
if command -v systemd-detect-virt >/dev/null; then
    systemd-detect-virt > virtualization.txt || test "$(cat virtualization.txt)" = none
    test "$(cat virtualization.txt)" = none || exit 2
fi
python3 -I -S -B kit/verify_ubuntu_wheel.py --check "$deps" --out preflight
python3 -I -S -B kit/verify_ubuntu_wheel.py --run "$deps" --out acceptance
cat acceptance/result.json
```

`--check` 仅按文件名筛选候选，不能证明 ABI 匹配。`--run` 以 pip 的实际选择和安装为准。请保留 `acceptance/result.json`、`commands.jsonl`、`install.json` 和主机记录。审核时核对原 wheel SHA、依赖版本、导入路径、pip check、13/13 与主机来源。操作系统检测无法单独证明是用户原生机器，自动输出始终保留 `native_host_verified=false`。不计入真机性能、第二台机械臂或设备同步验收。下一步在条件满足后复核目标主机，P2-03 模板可独立评审，暂缓 P3。
