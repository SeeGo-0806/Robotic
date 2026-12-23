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
    [ValidatePattern('^[A-Za-z0-9_-][A-Za-z0-9_.-]*$')]
    [string]$RunName = "grasp_v1_5070ti",
    [string]$UbuntuEnv = "conda:train5070_yolo",
    [string]$JobId = ""
)

$ErrorActionPreference = "Stop"

$RoboticRoot = "C:\Robotic"
$ProcessedDir = Join-Path $RoboticRoot "projects\grasp\01_data_collection\processed\$DatasetName"
$TrainCodeDir = Join-Path $RoboticRoot "projects\grasp\02_model_training"
$DeployModelsDir = Join-Path $RoboticRoot "projects\grasp\03_inference_deploy\models"
$PullRoot = Join-Path $RoboticRoot "projects\grasp\02_model_training\logs\remote_pulls\$RunName"
$PullStagingDir = Join-Path $PullRoot ([guid]::NewGuid().ToString("N"))

if (-not (Get-Command zzz -ErrorAction SilentlyContinue)) {
    throw "未找到全局 zzz CLI，请先运行: uv tool install -e C:\AGY\zzz-train\cli"
}

if ($Action -eq "push-data") {
    if (-not (Test-Path -LiteralPath $ProcessedDir -PathType Container)) {
        throw "未找到数据集目录 $ProcessedDir"
    }
    . "$PSScriptRoot\bridge_5070.ps1"
    Connect-TrainingBridge
    & zzz dataset push $ProcessedDir --name $DatasetName
    if ($LASTEXITCODE -ne 0) { throw "数据集上传失败 (ExitCode=$LASTEXITCODE)" }
    return
}

if ($Action -eq "pull" -and -not $JobId) { throw "pull 需要 -JobId" }
. "$PSScriptRoot\bridge_5070.ps1"
Connect-TrainingBridge
# 每次回传使用空目录，避免同名实验或上次失败残留参与部署。
New-Item -ItemType Directory -Path $PullStagingDir -Force | Out-Null
if ($Action -eq "submit") {
    $remoteCmd = "python scripts/train_yolo11_seg.py --data `$ZZZ_DATA_DIR/dataset.yaml --config configs/yolo11_seg_rtx5070ti.yaml --run-name $RunName --output-dir `$ZZZ_OUTPUT_DIR"
    & zzz run --name $RunName --env $UbuntuEnv --dataset $DatasetName --dir $TrainCodeDir --cmd $remoteCmd -f --pull-dir $PullStagingDir --pull-preset summary --deploy-models
} else {
    & zzz pull $JobId -o $PullStagingDir --preset summary --deploy-models
}
if ($LASTEXITCODE -ne 0) { throw "任务或回传失败 (ExitCode=$LASTEXITCODE)，已停止部署。" }

# 仅接受 train_yolo11_seg.py 导出的同名模型与元数据，忽略训练目录内的 best.onnx。
$exportDir = Join-Path $PullStagingDir "outputs\deploy_models"
if (-not (Test-Path -LiteralPath $exportDir -PathType Container)) {
    throw "未找到部署导出目录 $exportDir（请确认训练脚本已成功导出 ONNX 与元数据）"
}
$models = @(Get-ChildItem -LiteralPath $exportDir -File -Filter "*.onnx")
if ($models.Count -ne 1) { throw "预期一个部署模型，实际 $($models.Count) 个。请检查 $exportDir" }
$model = $models[0]
$metaPath = Join-Path $exportDir ($model.BaseName + "_meta.json")
if (-not (Test-Path -LiteralPath $metaPath -PathType Leaf)) {
    throw "缺少同名元数据文件: $metaPath"
}
$meta = Get-Item -LiteralPath $metaPath
if ($model.Length -eq 0 -or $meta.PSIsContainer -or $meta.Length -eq 0) { throw "部署文件为空或无效" }
$metadata = Get-Content -LiteralPath $meta.FullName -Raw -Encoding UTF8 | ConvertFrom-Json
if ($null -eq $metadata) { throw "模型元数据无效" }
New-Item -ItemType Directory -Path $DeployModelsDir -Force | Out-Null
foreach ($file in @($model, $meta)) {
    $dest = Join-Path $DeployModelsDir $file.Name
    $tmpDest = Join-Path $DeployModelsDir (".tmp_" + [guid]::NewGuid().ToString("N") + "_" + $file.Name)
    Copy-Item -LiteralPath $file.FullName -Destination $tmpDest -Force
    if ((Get-Item -LiteralPath $tmpDest).Length -ne $file.Length) {
        Remove-Item -LiteralPath $tmpDest -Force -ErrorAction SilentlyContinue
        throw "部署文件复制字节数校验失败: $($file.Name)"
    }
    Move-Item -LiteralPath $tmpDest -Destination $dest -Force
    Write-Host "[OK] 已归位 $dest"
}
