# P2-02 第 4 项 · 动力学档案与正运动学离线复核

2026-12-20 · 交接 044 → 045 · Codex · **本批源码离线通过**。控制器和工作台构建仍在 Studio，第 4 项未整体验收。

## 依赖变化

| 范围 | 原路径 | 实际变更 |
|---|---|---|
| 档案 | worker 构造时延迟导入 dynamics_sysid，辨识模块又导入 worker 的计时工具 | [核心档案与回归计算](../../packages/robot_core/robot_core/alicia_dynamics.py) 接受显式 YAML 路径。[Studio 默认路径](../../apps/studio/calibration/dynamics_profiles.py) 继承核心管理器，保留既有默认值。旧 [dynamics_sysid](../../apps/studio/calibration/dynamics_sysid.py) 转发原符号。冷启动不再加载整个辨识运行器 |
| 正运动学 | worker 直接写六轴角度，读取 grasp_center 和 link6 | [核心 FK](../../packages/robot_core/robot_core/alicia_fk.py) 只操作调用方提供的模型和数据，返回世界坐标下的抓取点、link6 位置和旋转矩阵。原 _update_fk_fields 继续转发。模型数据可变，调用方负责其生命周期 |
| 运动与力控 | 经 Studio 两个转发模块引用核心对象 | [worker](../../apps/studio/drivers/real_robot_worker.py) 直接从 robot_core.motion 和 force_control 导入原对象。旧入口保留，10 个符号均检查对象身份 |
| 未迁出 | Studio 安全配置、默认动力学路径、工作台组装 | worker 保留这三处 Studio 引用。scene_builder 依赖本地 MJCF、网格和标定，真实辨识与调参入口仍在 Studio。底层 Alicia-M 适配器对 Studio 控制器的最后一处静态例外尚在 |

没有调整前馈公式、限幅、速度表或现役配置。修正公式注释以符合既有实现，遥测 bias 不进入重力前馈。旧档案管理器对损坏 YAML 的默认回退行为保留。核心管理器仍可按显式路径写文件，测试只写新日志目录中的合成档案。

## 对照设计与结果

主仓 `C:\Robotic`，HEAD `ba76d199bdb30798d84eef0a91ed869ebe8d0c7d`，接手状态与 044 结束一致。先在未迁移的实现上记录输出，再用 Studio 原入口和禁止 Studio、apps、projects 导入的核心进程分别复算。所有设备接口保持隔离，数值组仅允许 MuJoCo 4.1.0 CPU 计算。用路径替身定位本地 synriard 模型资源，无设备 SDK 导入和设备 I/O。

复用 `apps/studio/tests/test_v4_modules.py` 第 9 节合成输入。15 秒、步长 0.010 秒，含首尾共 1,501 帧。0.28 kg 合成负载，质心 [0.025, −0.015, 0.065] m。冻结工作台模型、初始 qpos、保护配置副本及位置、速度、加速度。没有启动辨识实验或重拟合物理参数。

| 项目 | 结果 |
|---|---|
| 10 组数组 | 输入、自由度索引、负载参数、PD 先验、FK、重力、回归矩阵、七维力矩、势能差分、8 组开关组合全部一致。3 份 outputs.npz 逐字节相同 |
| 独立计算检查 | 每帧核对抓取点与 link6 刚体变换，验证七维末项为 0 及力矩限幅。控制器已辨识分支逐帧对照直接调用。固定姿态负载重力与势能中心差分最大绝对差 1.0713×10⁻¹⁰ N·m，阈值 10⁻⁵ |
| 合成档案 | 缺文件、非法 YAML 回退未辨识，未知档案拒绝激活，合成档案写入、重读、选择和控制器绑定通过，三个 YAML 摘要一致 |
| 迁移前后控制回归 | all 18/18、edges 12/12、regression 44/44，前后用例和结构化结果一致，组间部分重叠。失读轮询本次均 33 次。静态边界 1/1 |

## 本地证据

`C:\Robotic\runtime_logs\p202_044\` 保留 `before.txt`、`after.txt`、`inputs.json`、`final_hashes.json`、`audit.txt`、`results.txt`、`compare.txt`、`trial.txt`（迁移前）、`studio_checked.txt`、`core_checked.txt`、`static.txt` 和各组 `before_*`、`after_*`。`replay_path.txt` 指向按下方命令再次复核的两个目录。

- `runtime_logs/p2044_before/` 为冻结输入与旧输出，`p2044_studio_checked/` 为最终 Studio 结果，`p2044_core_checked/` 为无 Studio 结果。
- `outputs.npz` SHA-256 为 `C925488ACAC1D3CC1E87A8391B1CACBA20066A89DC4E4CE020A54E71D1650609`。
- `synthetic.yaml` SHA-256 为 `DAD1B7A0BAB8027BBB0CECB0C8EEBA590A40673220CB849D1D28A38F10B536C1`。

## 复现

使用本机 msdk、原模型资源及冻结证据，无需回滚。每次新建独立输出目录。[隔离入口](../../packages/robot_core/tests/controller_baseline.py) 与 [数值检查](../../packages/robot_core/tests/dynamics_cases.py) 均在本仓。核心进程从已冻结的 MJB 加载，不需要重新组装场景。跨版本 MJB 兼容和跨平台位级相等未验证。

```powershell
Set-Location C:\Robotic\runtime_logs
$py = 'C:\AGY\Miniconda3\envs\msdk\python.exe'
$tests = '..\packages\robot_core\tests'
$test = "$tests\controller_baseline.py"
$id = 'p2044_' + [guid]::NewGuid().ToString('N')
$studio = $id + '_studio'
$core = $id + '_core'
& $py -I -S -B -X utf8 $test --dynamics $studio
if ($LASTEXITCODE) { throw 'studio' }
& $py -I -S -B -X utf8 $test --dynamics $core --core-fixture p2044_before
if ($LASTEXITCODE) { throw 'core' }
foreach ($name in 'outputs.npz','synthetic.yaml') {
    if ((Get-FileHash "p2044_before\$name").Hash -ne (Get-FileHash "$studio\$name").Hash) { throw $name }
}
foreach ($group in 'all','edges','regression') {
    & $py -I -S -B -X utf8 $test --group $group 2>&1 | Tee-Object "$studio\$group.txt" | Select-Object -Last 4
    if ($LASTEXITCODE) { throw $group }
}
& $py -I -S -B -X utf8 "$tests\test_architecture_boundaries.py" TestRobotCoreArchitectureBoundaries.test_no_new_forbidden_static_imports_in_robot_core -v
if ($LASTEXITCODE) { throw 'imports' }
```

## 下一步与限制

数值一致只能证明这组输入的迁移行为稳定。真实前馈跟踪、负载辨识准确度、停泊与夹持、Ubuntu 安装、完整 UI 和无 Studio 的整套控制器仍待验。下一卡可先评审模型与数据由调用方提供时的初始化、失败清理和复用约定。保留现有场景工厂作为兼容默认入口，未获实机授权时继续隔离测试。
