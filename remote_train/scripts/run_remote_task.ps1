<#
.SYNOPSIS
    通用“懒人一键把任意小训练/脚本丢给 Ubuntu RTX 5070 (ZZZ) 跑”统一入口
.DESCRIPTION
    适用于个人日常实验，也作为 AGENTS.md 推荐给任意 AI 助手的标准远程执行包装器：
      1) 先检查 5070 联机状态（换 Wi-Fi 断线时给出直观中文指引）；
      2) 若提供 -DatasetDir，自动增量同步数据集到 /data/zzz-train-storage（已传文件秒跳过）；
      3) 自动打包 -CodeDir 提交到 5070 单卡 FIFO 队列，注入 $ZZZ_DATA_DIR 与 $ZZZ_OUTPUT_DIR；
      4) 默认实时跟随日志（按 Ctrl+C 只退出本地日志查看，不会中断远程 5070 训练），
         加 -Detach 可提交后立刻返回；
      5) 跑完自动拉回精简结果包（权重 + 图表 + 日志）到本地 -OutDir。
.EXAMPLE
    # 不需要数据集的纯脚本/小实验：
    powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\run_remote_task.ps1 `
        -Name "quick_exp" -CodeDir "C:\Robotic\tutorials\my_courses" `
        -Env "conda:train5070_yolo" -Cmd "python train.py --out `$ZZZ_OUTPUT_DIR"

    # 带数据集增量上传 + 后台运行 + 指定结果目录：
    powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\run_remote_task.ps1 `
        -Name "grasp_exp2" -CodeDir "C:\Robotic\projects\grasp\02_model_training" `
        -Env "conda:train5070_yolo" -DatasetName "20261210_grasp_v1" `
        -DatasetDir "C:\Robotic\projects\grasp\01_data_collection\processed\20261210_grasp_v1" `
        -Cmd "python scripts/train_yolo11_seg.py --data `$ZZZ_DATA_DIR/dataset.yaml --config configs/yolo11_seg_rtx5070ti.yaml --run-name grasp_exp2 --output-dir `$ZZZ_OUTPUT_DIR" `
        -OutDir "C:\Robotic\projects\grasp\02_model_training\logs\remote_pulls\grasp_exp2"
#>
param(
    [string]$Name = "",

    [Parameter(Mandatory = $true)]
    [string]$CodeDir,

    [Parameter(Mandatory = $true)]
    [string]$Cmd,

    [string]$Env = "conda:train5070_yolo",
    [string]$DatasetName = "",
    [string]$DatasetDir = "",
    [string]$OutDir = "",

    [ValidateSet("summary", "all")]
    [string]$PullPreset = "summary",

    [switch]$Detach,
    [switch]$DryRun
)

$ErrorActionPreference = "Stop"

if (-not $Name) {
    $Name = "exp_" + (Get-Date -Format "yyyyMMdd_HHmmss")
}
if ($Name -notmatch '^[A-Za-z0-9._-]+$') {
    throw "实验名 -Name 仅允许英文、数字、点、下划线、连字符: $Name"
}
if (-not (Test-Path $CodeDir -PathType Container)) {
    throw "未找到本地代码目录 -CodeDir: $CodeDir"
}
if ($DatasetDir -and -not (Test-Path $DatasetDir -PathType Container)) {
    throw "未找到本地数据集目录 -DatasetDir: $DatasetDir"
}
if ($DatasetDir -and -not $DatasetName) {
    $DatasetName = Split-Path -Path $DatasetDir -Leaf
}
if (-not $OutDir) {
    $OutDir = Join-Path "C:\Robotic\runtime_logs\remote_pulls" $Name
}

if (-not (Get-Command zzz -ErrorAction SilentlyContinue)) {
    throw "未找到全局 zzz 命令！请确认已安装 C:\AGY\zzz-train\cli。"
}

Write-Host "============================================================" -ForegroundColor Cyan
Write-Host "  ZZZ-RTX5070 通用远程任务提交器" -ForegroundColor Cyan
Write-Host "  实验名称 : $Name" -ForegroundColor White
Write-Host "  远端环境 : $Env" -ForegroundColor White
Write-Host "  代码目录 : $CodeDir" -ForegroundColor White
if ($DatasetName) {
    Write-Host "  挂载数据 : $DatasetName $(if ($DatasetDir) { "(同步源: $DatasetDir)" } else { "(复用远端已缓存)" })" -ForegroundColor White
}
Write-Host "  启动命令 : $Cmd" -ForegroundColor White
Write-Host "  本地回传 : $OutDir (preset=$PullPreset)" -ForegroundColor White
Write-Host "============================================================" -ForegroundColor Cyan

# 1. 联机前置体检（换 Wi-Fi 断线时第一时间友好提示）
if (-not $DryRun) {
    Write-Host "[1/3] 正在检查 Ubuntu RTX 5070 联机状态..." -ForegroundColor Cyan
    . "$PSScriptRoot\bridge_5070.ps1"
    Connect-TrainingBridge
    # Windows PowerShell 5.1 将重定向的 stderr 包装为错误记录，保留退出码供下方诊断。
    $previousPreference = $ErrorActionPreference
    try {
        $ErrorActionPreference = "Continue"
        $statusOut = & zzz status 2>&1 | ForEach-Object { $_.ToString() }
    } finally {
        $ErrorActionPreference = $previousPreference
    }
    if ($LASTEXITCODE -ne 0) {
        Write-Host ""
        Write-Host "[ERR] 无法连接到 ZZZ-RTX5070 (http://127.0.0.1:8765)！" -ForegroundColor Red
        Write-Host "      原始返回: $($statusOut -join ' ')" -ForegroundColor DarkGray
        Write-Host ""
        Write-Host "  快速恢复 3 步（换 Wi-Fi / 电脑休眠唤醒 / Gullix 端口残留占用）：" -ForegroundColor Yellow
        Write-Host "    1. 检查 Tailscale 两端是否在线，或在 Gullix 中重连 ZZZ#gullix_zzz" -ForegroundColor White
        Write-Host "    2. 在「服务」页确认 127.0.0.1:2222 与 127.0.0.1:8765 映射已开启（若提示端口被占用，运行 remote_train\scripts\recover_gullix_bridge.ps1 -RestartGullix -WaitReady）" -ForegroundColor White
        Write-Host "    3. 双击 workspaces\launchers\08_打开5070训练控制台_zzz.bat 复查" -ForegroundColor White
        exit 1
    }
    foreach ($line in $statusOut) { Write-Host "      $line" -ForegroundColor Green }
}

# 2. 按需增量上传数据集
if ($DatasetDir) {
    Write-Host "[2/3] 正在增量同步数据集 [$DatasetName] 到 5070 (/data/zzz-train-storage)..." -ForegroundColor Cyan
    if ($DryRun) {
        Write-Host "  [DRY-RUN] zzz dataset push `"$DatasetDir`" --name `"$DatasetName`"" -ForegroundColor Yellow
    } else {
        & zzz dataset push $DatasetDir --name $DatasetName
        if ($LASTEXITCODE -ne 0) { throw "数据集同步失败 (ExitCode=$LASTEXITCODE)" }
    }
} else {
    Write-Host "[2/3] 无需上传新数据集，直接进入任务提交。" -ForegroundColor DarkGray
}

# 3. 提交任务到 ZZZ 单卡队列
$runArgs = @(
    "run",
    "--name", $Name,
    "--env", $Env,
    "--dir", $CodeDir,
    "--cmd", $Cmd
)
if ($DatasetName) {
    $runArgs += @("--dataset", $DatasetName)
}
if (-not $Detach) {
    New-Item -ItemType Directory -Path $OutDir -Force | Out-Null
    $runArgs += @("-f", "--pull-dir", $OutDir, "--pull-preset", $PullPreset)
}

Write-Host "[3/3] 正在提交训练任务到 ZZZ-RTX5070（Web 实时面板: http://127.0.0.1:8765）..." -ForegroundColor Cyan
if ($DryRun) {
    Write-Host "  [DRY-RUN] zzz $($runArgs -join ' ')" -ForegroundColor Yellow
    return
}

if (-not $Detach) {
    Write-Host "      提示: 实时日志跟踪中按 Ctrl+C 只会退出本地查看，不会中断 5070 远端训练！" -ForegroundColor DarkGray
}

& zzz @runArgs
if ($LASTEXITCODE -ne 0) {
    throw "任务执行或拉回失败 (ExitCode=$LASTEXITCODE)。可在 http://127.0.0.1:8765 查看完整日志。"
}

Write-Host ""
if ($Detach) {
    Write-Host "[OK]  任务已投递到 5070 后台队列！随时在 http://127.0.0.1:8765 或运行 `zzz jobs` 查看进度。" -ForegroundColor Green
} else {
    Write-Host "[OK]  任务完成且结果已拉回到: $OutDir" -ForegroundColor Green
}
