<#
.SYNOPSIS
    Robotic 目标抓取项目 <-> Ubuntu RTX 5070 Ti (ZZZ) 一键工作流脚本
.DESCRIPTION
    支持三个动作：
      -Action push-data : 将本地 processed 数据集增量推送到 ZZZ 持久化缓存
      -Action submit    : 提交 projects/grasp/02_model_training 到 5070 Ti 训练并跟踪日志
      -Action pull      : 拉回训练结果并自动把 .onnx / _meta.json 归位到 projects/grasp/03_inference_deploy/models/
#>
param(
    [Parameter(Mandatory = $true)]
    [ValidateSet("push-data", "submit", "pull")]
    [string]$Action,

    [string]$DatasetName = "20261210_grasp_v1",
    [string]$RunName = "grasp_v1_5070ti",
    [string]$UbuntuEnv = "conda:train5070_yolo",
    [string]$JobId = ""
)

$ErrorActionPreference = "Stop"

$RoboticRoot = "C:\Robotic"
$ProcessedDir = Join-Path $RoboticRoot "projects\grasp\01_data_collection\processed\$DatasetName"
$TrainCodeDir = Join-Path $RoboticRoot "projects\grasp\02_model_training"
$DeployModelsDir = Join-Path $RoboticRoot "projects\grasp\03_inference_deploy\models"
$PullStagingDir = Join-Path $RoboticRoot "projects\grasp\02_model_training\logs\remote_pulls\$RunName"

if (-not (Get-Command zzz -ErrorAction SilentlyContinue)) {
    throw "未找到全局 zzz CLI，请先运行: uv tool install -e C:\AGY\zzz-train\cli"
}

switch ($Action) {
    "push-data" {
        if (-not (Test-Path $ProcessedDir)) {
            throw "本地未找到已划分数据集目录: $ProcessedDir (请先完成 Stage 3 prepare_and_split_dataset.py)"
        }
        Write-Host ">>> 正在增量上传数据集 [$DatasetName] 到 ZZZ (5070 Ti)..." -ForegroundColor Cyan
        & zzz dataset push $ProcessedDir --name $DatasetName
    }

    "submit" {
        New-Item -ItemType Directory -Path $PullStagingDir -Force | Out-Null
        New-Item -ItemType Directory -Path $DeployModelsDir -Force | Out-Null
        $remoteCmd = "python scripts/train_yolo11_seg.py --data `$ZZZ_DATA_DIR/dataset.yaml --config configs/yolo11_seg_rtx5070ti.yaml --run-name $RunName --output-dir `$ZZZ_OUTPUT_DIR"
        Write-Host ">>> 正在提交训练任务 [$RunName] 到 ZZZ ($UbuntuEnv)..." -ForegroundColor Cyan
        Write-Host "    代码目录: $TrainCodeDir"
        Write-Host "    数据集名: $DatasetName"
        Write-Host "    启动命令: $remoteCmd"
        & zzz run --name $RunName --env $UbuntuEnv --dataset $DatasetName --dir $TrainCodeDir --cmd $remoteCmd -f --pull-dir $PullStagingDir --pull-preset summary

        # 训练完成后若已自动拉回，同步归位 .onnx 与 _meta.json 到部署目录
        $onnxFiles = Get-ChildItem -Path $PullStagingDir -Recurse -Filter "*.onnx" -ErrorAction SilentlyContinue
        $metaFiles = Get-ChildItem -Path $PullStagingDir -Recurse -Filter "*_meta.json" -ErrorAction SilentlyContinue
        foreach ($f in ($onnxFiles + $metaFiles)) {
            Copy-Item -Path $f.FullName -Destination (Join-Path $DeployModelsDir $f.Name) -Force
            Write-Host "[OK] 已归位部署权重/元数据: $DeployModelsDir\$($f.Name)" -ForegroundColor Green
        }
    }

    "pull" {
        if (-not $JobId) {
            throw "执行 pull 动作必须提供 -JobId <任务ID>（可通过 zzz jobs 查看）"
        }
        New-Item -ItemType Directory -Path $PullStagingDir -Force | Out-Null
        New-Item -ItemType Directory -Path $DeployModelsDir -Force | Out-Null

        Write-Host ">>> 正在从 ZZZ 拉回任务 [$JobId] 的精简结果包到: $PullStagingDir" -ForegroundColor Cyan
        & zzz pull $JobId -o $PullStagingDir --preset summary

        # 自动归位 .onnx 与 _meta.json 到部署目录（供 msdk 真机直接读取）
        $onnxFiles = Get-ChildItem -Path $PullStagingDir -Recurse -Filter "*.onnx" -ErrorAction SilentlyContinue
        $metaFiles = Get-ChildItem -Path $PullStagingDir -Recurse -Filter "*_meta.json" -ErrorAction SilentlyContinue
        foreach ($f in ($onnxFiles + $metaFiles)) {
            Copy-Item -Path $f.FullName -Destination (Join-Path $DeployModelsDir $f.Name) -Force
            Write-Host "[OK] 已归位部署权重/元数据: $DeployModelsDir\$($f.Name)" -ForegroundColor Green
        }
        Write-Host ">>> 拉回完成！请核查图表并登记到 C:\Robotic\docs\experiment_log.md。" -ForegroundColor Green
    }
}
