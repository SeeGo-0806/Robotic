# P1 离线验收记录 · 交接 034 → 036

2026-12-20 · Codex 直接开发与自复核 · [路线图](../ROBOTIC_ROADMAP.md) · [交接板](../HANDOFF.md)

**P1-01 离线项通过。P1-02 合成单次记录与读回通过。** 13 个测试方法通过，另有存量清单审计、M1 探针和 6 个场景各两次的新进程读回。真机时钟同步、动态精度、在线记录开销及 Ubuntu 安装均未验收。本轮未启动设备、训练或远程任务，未修改现役标定、安全参数或 V6 运动逻辑，未重复 P0 和 P2 已验套件。

## 工作树与证据

- 唯一工作区 `C:\Robotic`，HEAD `ba76d199bdb30798d84eef0a91ed869ebe8d0c7d`。开工时 `git status --short -uall` 共 145 行（28 个已跟踪文件有改动，117 个未跟踪文件）。已有底座、文档、`safety_limits.yaml` 和 `dynamics_sysid.yaml` 等本地差异，本轮保留。旧远端复测结论不代替本地验证。
- Windows / msdk，Python 3.11.18、NumPy 2.4.6、OpenCV 5.1.0。运行时工作树摘要 `02f621b78058879b0c448a33f157987d88f6602c7e8d66a9777677b28642ae38` 由暂存差异和未暂存、未跟踪文件的路径与内容计算。该值对应生成记录时刻，后续测试及文档变动另见最终清单。
- 本地 `runtime_logs/p101_034/` 保存 `head.txt`、`before.txt`、`after.txt`、`protected.json`、`final_hashes.json` 和各项输出。16 个受保护文件逐字节摘要复核一致，包括全部原标定文件、共享安全配置、M1 读写与核验代码、V6 控制入口和几何函数。本地日志、原数据和运行目录不提交。
- 改动为 [types](../../packages/robot_core/robot_core/types.py)、[platform](../../packages/robot_core/robot_core/platform.py)、Mock 与 D405 适配器，以及 [grasp scripts](../../projects/grasp/03_inference_deploy/scripts/) 下的 `offline_location.py`、`location_fixture.py`、`audit_location_inputs.py`、`location_record.py`、`verify_location_records.py` 和两个测试。未抽取新公共包。旧 wheel 不包含本轮源码增量。

## P1-01 · 标定证据

M1 原 [探针](../../projects/auto_real2sim/docs/m1_3_attestation_probe.py) 在临时工作台用历史样本构造测试专用核验档案。原实现已重读并检查外部证据，故未改动 M1。`probe.txt` 与 `m1.txt` 对应如下。

| 临时输入 | 归档可读 | 原始字节摘要相符 | 准入 | 写回临时目标 |
|---|---|---|---|---|
| 核验文件原样 | 是 | 是 | 是 | 是 |
| 核验文件改动 | 是 | 否 | 否 | 否 |
| 核验文件缺失 | 是 | 无法匹配 | 否 | 否 |

原单测 1/1 进一步断言已存在目标字节未变，合法 V2 通过，设备不匹配、姿态样本变动被拒。测试档案使用 `OTHER / wrist_link6 / rev_attested`，仅证明准入逻辑。现役 `hardware/calibration/hand_eye_samples.json` 与 `workbench_sim2real.yaml` 的 SHA-256 前缀分别为 `AC7A10643E5B5931`、`E4198F66FB49B93E`。历史 `lesson02c_horaud` 的 4.03 mm 记录与 `calibrated` 标识未绑定当前序列号及安装版本，保留未验证状态。

## 坐标契约与手算对照

右手系，齐次列向量 `p_target = T_target_source @ p_source`。矩阵平移和深度用 m，旋转用正交矩阵且行列式为 +1，三角运算用 rad。关节接口保留度并核对弧度，夹宽保留 mm。下表机械几何沿用当前 Alicia-M 部署配置，换臂要重给几何与 FK。真机序列号和安装版本没有可核实绑定，表中所有合成相机数据固定为 `SYN-P1 / wrist / sim1`。

| 从源到目标 | 变换或操作 | 来源及边界 |
|---|---|---|
| link6 → base_link | `T_base_link6` | 真实链需对应采样的 FK。若 FK 明确给 tool0，则右乘 `Trans_z(-0.150)`。不能直接把 `T_base_ee` 当 link6。测试用显式矩阵 |
| tool0 → link6 | `T_link6_tool0 = Trans_z(+0.150)` | [部署几何](../../projects/grasp/03_inference_deploy/configs/grasp_deploy_config.yaml)，沿工具局部轴，不涉及相机身份 |
| 抓取中心 → link6 | `T_link6_grasp_center = Trans_z(+0.122)` | 同一几何配置。竖直向下时中心高 60 mm 对应 tool0 高 32 mm。V6 函数反向复核 |
| 彩色光学系 → link6 | `T_link6_cam_cv` | 历史外参见 workbench 的 wrist_camera，未准入。合成使用 `location_fixture.py` 独立给定的旋转和平移 |
| D405 原始深度 → 彩色像素 | 设备内外参与深度尺度，`rs.align(color)` | [驱动](../../apps/studio/drivers/realsense_d405.py) 做配准。两光学系不能假定重合。只接收已对齐的浮点米值，禁止重复缩放 |
| 彩色像素与深度 → 彩色光学系 | `[(u-cx)z/fx, (v-cy)z/fy, z]` | x 向右、y 向下、z 向前。此处限已校正零畸变、分辨率与内参完全匹配的输入。真实畸变处理未验 |

已知点用 96×72，`fx=fy=200`，主点 (48,36)，像素 (56,32)，深度 0.300 m。先得到相机点 (0.012, −0.006, 0.300)，绕 Z 正转 90° 加 (0.02, −0.01, 0.04)，得到 link6 点 (0.026, 0.002, 0.340)。再用 `diag(1,-1,-1)` 加 (0.30, 0, 0.40)，得到基座表面点 **(0.326, −0.002, 0.060) m**。M2 反投影、逆变换与独立期望相符，绝对容差 1e-7 m。V6 下探 14 mm 后抓取中心为 (0.326, −0.002, 0.046) m，夹宽 24 mm，未发动作。

`test_offline_location.txt` 中 5/5 通过，含 17 项拒绝子用例。缺深度返回 `missing_depth`，零值或 NaN 返回 `invalid_depth`，超龄返回 `stale`，换序列号或安装版本分别返回 `camera_changed`、`mount_changed`。另验错向标签、反射矩阵、度弧度混用、内参变化、错单位、错时钟和时间倒置。合法刚体矩阵被静默取逆仍可通过形状检查，本例用独立已知点检出超过 5 cm 的偏差，不能只靠矩阵格式判断方向。

## 时间证据与未验证条件

`get_snapshot()` 逐设备记录读取时刻，保留更早的接收记录。原 `timestamp`、采样和接收三者分开。Mock 在 `host.perf_counter` 采样，未知采样为 `None`。驱动处理后主机时间、快照汇总时间都不能反推出曝光时刻。详见[底座契约](../../packages/robot_core/README.md)。

| 数据源 | 检查 | 结论 |
|---|---|---|
| `projects/grasp/01_data_collection/raw/20261210_grasp_v1/metadata.csv` | SHA-256 `22bc44f7c9ef93c4fca500c8eb34c96c9591dc2451ab2f9625da6c4a01356935`，7 个会话，280 对 RGB 与深度文件存在 | 仅有秒级保存时间，同会话间隔中位数 8 s、标准差 8.648 s。280 对全部单列为无法对齐。真实采样时差、丢帧、抖动均为 null |
| `projects/auto_real2sim/workspace_runs/m3_verify_*/synthetic_capture/capture_manifest.json` | calib_block、l_bracket、mug_cylinder 各 11 帧，逐一对照 66 个 RGB/深度文件摘要，原 ID 和清单摘要见 `audit_location_inputs.txt` | 合成 unix_epoch_s，最大配对差 2.000093 ms，各组每帧周期中位数 1.5 s、周期标准差 0 ms、序号缺口 0。注入序号 0、1、3 检出缺口 1 |

离线预算假设有效速度 0.1 m/s，时差误差分配 2 mm，过期误差分配 5 mm。故配对差上限 20 ms、任一样本年龄上限 50 ms，等号允许，超出拒绝。采样、接收与计算时间需同域且满足 `0 < sample ≤ received ≤ now`。这些数只用于合成测试。

未来实测前须取得允许误差和实际峰值速度。按 `v_eff = |v| + r|ω|` 估算观测点速度上界。每设备保留时钟刻度、主机单调时间、序号和重启边界，分段拟合 `t_host = a·t_device + b`，独立校验漂移、传输延时和残差上界。配对差加不确定度不超过 `e_sync/v_eff`，样本年龄加不确定度不超过 `e_age/v_eff`。缺采样时间、偏移不可辨识或重启后尚未重新对齐时单独计数，禁止用于动作。当前未测这些参数。

## P1-02 · 最小合成记录

本地 `runtime_logs/runs/offline_c7e853aa9e2d/summary.json`。实验下每个场景一个 run，每 run 一个 trial。复用 RobotSnapshot、GraspObservation、DetectionResult 和 GraspPose6D。采用合成掩码与真实 V6 MaskDepthTopDownPredictor，没有加载权重或当前默认配置。输入包括 RGB-D、掩码、关节、时钟、外参、内参、几何和策略。无动作、控制参数、在线安全配置或模型的字段显式留空。未将 M3 清单冒充本次输入。

| 子目录 | 预期和实际状态 | 步骤与原因 |
|---|---|---|
| normal | success | location，block，索引 0 |
| no_depth | failed | geometry_gate / invalid_depth |
| stale | failed | geometry_gate / stale |
| no_pose | failed | geometry_gate / invalid_se3 |
| no_target | failed | detection / no_target |
| operator | interrupted | before_location / operator_interrupt，模拟中断，成功数 0，incomplete 为真 |

每个目录由两个新进程读回，12/12 与原记录匹配，两个进程的输出逐字节相同。坐标、矩阵和夹宽按各自原单位绝对容差 1e-7、相对容差 0 比较。独立复查 `no_depth` 两次，含启动与断言分别耗时 1.043、1.071 s（`failed_read.json`）。这是机器耗时，不含人工查找和研发时间。

`COMMITTED` 最后写入 manifest 摘要，manifest 覆盖 inputs、observation、events 和 metrics。缺标记、内容损坏、重复目录均拒绝。摘要用于检查一致性，不能证明来源真实性。`test_location_record.txt` 中 7/7 通过，包括新进程损坏拒绝、模拟磁盘异常、积压、覆盖保护、中断及禁止默认加载与平台连接。容量 1 的阻塞写入测试拒绝第 3 次提交，收尾报告丢失 1 条。本次六个合成场景队列观测峰值为 5，丢失 0 条。

在预制小型合成场景上每组 20 次，预测耗时中位数/P95 为 0.529/0.560 ms，预测加异步入队为 0.687/1.243 ms。队列观测峰值 17，丢失 0。未计场景生成、收尾等待、真实控制和传感器延迟。仅离线编排线程调用 `finish()`，在线接入仍待验证。

## 复现命令

在本机 PowerShell 使用已注册主仓的 msdk。存量审计依赖上述本地资料。再次生成会创建新 ID，保留原记录。请勿使用 `-O` 关闭断言。

```powershell
Set-Location C:\Robotic
git rev-parse HEAD
git status --short -uall
$py = 'C:\AGY\Miniconda3\envs\msdk\python.exe'
$log = 'C:\Robotic\runtime_logs\p101_034'
$env:TMP = $log
$env:TEMP = $log
$env:PYTHONDONTWRITEBYTECODE = '1'
$env:PYTHONUTF8 = '1'
Set-Location runtime_logs
$d = '../projects/grasp/03_inference_deploy/scripts'
$m = '../projects/auto_real2sim'
& $py -B -X utf8 "$m/docs/m1_3_attestation_probe.py"
if ($LASTEXITCODE) { throw 'probe' }
& $py -B -X utf8 "$m/01_camera_calibration/tests/test_m1_camera_and_calib.py" TestM1P0Fixes.test_p0_2_offline_samples_provenance_and_attestation -v
if ($LASTEXITCODE) { throw 'M1' }
foreach ($name in 'test_offline_location','audit_location_inputs','test_location_record','verify_location_records') {
    & $py -B -X utf8 "$d/$name.py"
    if ($LASTEXITCODE) { throw $name }
}
$dir = 'C:\Robotic\runtime_logs\runs\offline_c7e853aa9e2d'
foreach ($case in 'normal','no_depth','operator') {
    & $py -B -X utf8 "$d/verify_location_records.py" --read "$dir/$case"
    if ($LASTEXITCODE) { throw $case }
}
$a = & $py -B -X utf8 "$d/audit_location_inputs.py" | Out-String | ConvertFrom-Json
if ($LASTEXITCODE -or $a.pairs -ne 280 -or $a.synthetic.Count -ne 3) { throw 'archive' }
foreach ($item in $a.synthetic) {
    if ($item.frames -ne 11 -or $item.gaps -ne 0 -or $item.jitter_std_ms -ne 0 -or [math]::Abs($item.max_skew_ms - 2) -gt .001) { throw 'synthetic' }
}
if ($a.unsynchronized -ne 280 -or $null -ne $a.real_skew_ms -or $null -ne $a.real_drops -or $null -ne $a.real_jitter_ms) { throw 'unknown evidence' }
foreach ($file in (Get-Content "$log/protected.json" -Raw -Encoding utf8 | ConvertFrom-Json)) {
    if ((Get-FileHash -LiteralPath $file.Path).Hash -ne $file.Hash) { throw $file.Path }
}
```

`verify_location_records.txt` 保存首轮生成路径和每个结果。成功复现被拒案例时命令退出 0，事件仍为 failed。篡改字节的负例由测试在独立临时目录构造，子进程须非零退出，不触碰原记录。

## 下一张卡

复核时按上方命令再次生成 `offline_e2fc4b534117`，六个场景结果与首轮一致，原目录中的成功、拒绝和中断也单独读回。`runtime_logs/p101_034/recheck.txt` 末行是 `PASS P1 OFFLINE RECHECK`。收尾时 `git status --short -uall` 共 154 行，较开工增加 `types.py` 的修改状态、7 个新脚本和本报告，其余本轮编辑位于已有改动的文件中。

P1-03 只读 Replay。以这六份记录做输入，补只读后端和硬件调用计数、替换预测器后独立输出、已知点多样本各轴偏差与三维误差中位数/P95/最大值、排除统计和耗时。当前已验证读回，不提前签收完整 Replay。真机同步、在线延迟、带畸变相机与安装身份、Ubuntu wheel 仍是独立待验项。
