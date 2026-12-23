<#
.SYNOPSIS
    Robotic 统一防错任务启动器（自动绑定正确环境与工作目录，杜绝用错环境与杂散日志）
.EXAMPLE
    powershell -ExecutionPolicy Bypass -File C:\Robotic\workspaces\launchers\run_task.ps1 studio
    powershell -ExecutionPolicy Bypass -File C:\Robotic\workspaces\launchers\run_task.ps1 test-all
#>
param(
    [Parameter(Position = 0)]
    [ValidateSet("menu", "studio", "capture", "split-selftest", "train-help", "grasp-dry", "zzz-check", "zzz-console", "env-check", "test-all")]
    [string]$Task = "menu",

    [Parameter(ValueFromRemainingArguments = $true)]
    [string[]]$ExtraArgs
)

$ErrorActionPreference = "Stop"

$RoboticRoot = "C:\Robotic"
$MsdkPy = "C:\AGY\Miniconda3\envs\msdk\python.exe"
$TrainPy = "C:\AGY\Miniconda3\envs\grasp_train\python.exe"
$LogsDir = Join-Path $RoboticRoot "runtime_logs"
New-Item -ItemType Directory -Path $LogsDir -Force | Out-Null

function Show-Banner($title, $envLabel) {
    Write-Host ""
    Write-Host "============================================================" -ForegroundColor Cyan
    Write-Host "  $title" -ForegroundColor Cyan
    Write-Host "  锁定环境: $envLabel" -ForegroundColor Yellow
    Write-Host "============================================================" -ForegroundColor Cyan
}

if ($Task -eq "menu") {
    Write-Host ""
    Write-Host "================ Robotic 统一防错启动菜单 ================" -ForegroundColor Cyan
    Write-Host "  [1] 启动实验室上位机 V4                (环境: msdk)"
    Write-Host "  [2] D405 数据集采集                    (环境: msdk)"
    Write-Host "  [3] Stage 3 数据集零泄露划分离线自测    (环境: msdk)"
    Write-Host "  [4] 查看本机 YOLO11-Seg 训练参数帮助   (环境: grasp_train)"
    Write-Host "  [5] Stage 5 视觉抓取离线回放/合成预览 (--dry-run，不联机) (环境: msdk)"
    Write-Host "  [6] 远程 5070 (ZZZ) 全链路联机体检     (工具: zzz + SSH)"
    Write-Host "  [7] 打开远程 5070 训练控制台           (工具: Gullix + Web)"
    Write-Host "  [8] 检查本机全部 3 套环境健康状态"
    Write-Host "  [9] 运行上位机与抓取全套离线自动化测试"
    Write-Host "==========================================================" -ForegroundColor Cyan
    $choice = Read-Host "请输入编号 (1-9)"
    $map = @{
        "1" = "studio"; "2" = "capture"; "3" = "split-selftest"; "4" = "train-help";
        "5" = "grasp-dry"; "6" = "zzz-check"; "7" = "zzz-console"; "8" = "env-check"; "9" = "test-all"
    }
    if (-not $map.ContainsKey($choice)) {
        Write-Host "已取消。"
        exit 0
    }
    $Task = $map[$choice]
}

switch ($Task) {
    "studio" {
        Show-Banner "启动 Alicia-M 实验室上位机 V4" "msdk ($MsdkPy)"
        Set-Location $LogsDir
        & $MsdkPy (Join-Path $RoboticRoot "launch_studio.py") @ExtraArgs
    }
    "capture" {
        Show-Banner "Stage 1: D405 视觉数据集采集" "msdk ($MsdkPy)"
        $dataset = Read-Host "数据集目录名 (默认 20261210_grasp_v1)"
        if (-not $dataset) { $dataset = "20261210_grasp_v1" }
        $session = Read-Host "本次采集批次 session_id (如 S01_daylight)"
        if (-not $session) { $session = "S01_daylight" }
        $height = Read-Host "初始高度 high 或 low (默认 high)"
        if (-not $height) { $height = "high" }
        Set-Location $LogsDir
        & $MsdkPy (Join-Path $RoboticRoot "projects\grasp\01_data_collection\scripts\capture_d405_dataset.py") --dataset $dataset --session $session --height $height @ExtraArgs
    }
    "split-selftest" {
        Show-Banner "Stage 3: 数据集零泄露划分离线自测" "msdk ($MsdkPy)"
        & $MsdkPy (Join-Path $RoboticRoot "projects\grasp\01_data_collection\scripts\prepare_and_split_dataset.py") --self-test
    }
    "train-help" {
        Show-Banner "Stage 4: 本机 RTX 3060 YOLO11-Seg 训练" "grasp_train ($TrainPy)"
        & $TrainPy (Join-Path $RoboticRoot "projects\grasp\02_model_training\scripts\train_yolo11_seg.py") --help
        Write-Host "`n正式训练示例：" -ForegroundColor Green
        Write-Host "  $TrainPy C:\Robotic\projects\grasp\02_model_training\scripts\train_yolo11_seg.py --data C:\Robotic\projects\grasp\01_data_collection\processed\20261210_grasp_v1\dataset.yaml --run-name grasp_v1_yolo11s"
    }
    "grasp-dry" {
        Show-Banner "Stage 5: 视觉抓取严格离线预览 (--dry-run，禁止真机联机与执行)" "msdk ($MsdkPy)"
        $forwardArgs = @()
        foreach ($arg in @($ExtraArgs)) {
            $token = [string]$arg
            $lower = $token.ToLowerInvariant()
            if ($lower -match '^(--e|-e)' -or $lower -eq '/execute') {
                [Console]::Error.WriteLine("[04 安全拦截] grasp-dry 预览入口严禁传入执行参数或缩写 ($token)，真机执行已阻断。")
                exit 4
            }
            if ($lower -match '^--p') {
                [Console]::Error.WriteLine("[04 安全拦截] grasp-dry 为严格离线预览，禁止传入真机串口参数或缩写 ($token)。")
                exit 2
            }
            if ($lower -match '^--d' -and $lower -ne '--dry-run') {
                [Console]::Error.WriteLine("[04 安全拦截] 禁止使用模糊参数缩写 ($token)，请使用完整参数 --dry-run。")
                exit 2
            }
            if ($lower -eq '--dry-run') {
                continue
            }
            $forwardArgs += $token
        }
        Set-Location $LogsDir
        & $MsdkPy (Join-Path $RoboticRoot "projects\grasp\03_inference_deploy\scripts\run_grasp_pipeline.py") --dry-run @forwardArgs
        if ($LASTEXITCODE -ne 0) {
            exit $LASTEXITCODE
        }
    }
    "zzz-check" {
        Show-Banner "远程 Ubuntu RTX 5070 (ZZZ) 全链路联机体检" "全局 zzz CLI + Gullix + SSH"
        & powershell -ExecutionPolicy Bypass -File (Join-Path $RoboticRoot "remote_train\scripts\sync_check.ps1") -TestSsh
    }
    "zzz-console" {
        Show-Banner "打开远程 Ubuntu RTX 5070 (ZZZ) 训练控制台" "全局 zzz CLI + Gullix + Web"
        & powershell -ExecutionPolicy Bypass -File (Join-Path $RoboticRoot "remote_train\scripts\open_5070_console.ps1")
    }
    "env-check" {
        Show-Banner "检查本机 3 套环境健康状态" "msdk + grasp_train + zzz"
        Write-Host "[1/3] msdk:" -ForegroundColor Green
        & $MsdkPy -c "import alicia_m_sdk, alicia_d_sdk, mujoco, PySide6, pyrealsense2, onnxruntime, studio, shared; print('  OK | M:', alicia_m_sdk.__file__); print('  OK | studio:', studio.__file__); print('  OK | ort:', onnxruntime.__version__)"
        Write-Host "[2/3] grasp_train:" -ForegroundColor Green
        & $TrainPy -c "import torch, ultralytics, onnx, onnxruntime, shared; print('  OK | Torch:', torch.__version__, 'CUDA:', torch.cuda.is_available(), torch.cuda.get_device_name(0) if torch.cuda.is_available() else 'CPU'); print('  OK | Ultralytics:', ultralytics.__version__)"
        Write-Host "[3/3] zzz CLI:" -ForegroundColor Green
        $z = Get-Command zzz -ErrorAction SilentlyContinue
        if ($z) { Write-Host "  OK | $($z.Source)" } else { Write-Host "  ERR | zzz 未安装" -ForegroundColor Red }
    }
    "test-all" {
        Show-Banner "运行全套离线自动化验收测试" "msdk ($MsdkPy)"
        Set-Location $LogsDir
        & $MsdkPy (Join-Path $RoboticRoot "apps\studio\tests\test_v4_modules.py")
        & $MsdkPy (Join-Path $RoboticRoot "projects\grasp\01_data_collection\scripts\prepare_and_split_dataset.py") --self-test
        & $MsdkPy (Join-Path $RoboticRoot "projects\grasp\03_inference_deploy\scripts\grasp_pose_estimator.py") --self-test
    }
}
