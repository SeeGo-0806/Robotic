# 从空目录建立离线实验

## 从 Studio 主页开始

点右上角「＋ 新建离线实验」，填写英文项目名，选模板和保存目录，再点「创建并运行」。面板调用同一 CLI，执行时不切换工作台。结束后可打开报告。重复名称不会覆盖已有项目。面板没有相机、串口或机械臂参数。

- 通用关节、六轴夹爪使用 Mock，可选六轴或七轴，专用模板会拒绝不兼容设备。
- 只读回放可选「内置合成观测」或「已有运行目录」。后者须选择包含 manifest.json 的单次运行目录，选错时不会自动切回示例。初始记录保留不变，复算使用项目内 recording 的独立副本。

## 从命令行开始

在 Windows PowerShell 中执行以下命令。首次会生成项目、检查配置、运行一次 Mock 并打印报告路径。目标应为新目录或空目录。项目名称用英文字母开头，允许字母、数字、下划线及短横线，最长 63 个字符。

```powershell
Set-Location C:\Robotic
$py='C:\AGY\Miniconda3\envs\msdk\python.exe'
& $py -I -B -X utf8 apps/experiments/create.py projects/my_joint
```

## 选模板

| --template | 默认设备 | 成功判据 |
|---|---|---|
| joint（默认） | 六轴 Mock | 根据实际自由度生成关节目标，每个关节反馈等于配置的角度 |
| pinch | 六轴 Mock 和并联夹爪 | 验证六轴姿态，完成后再检查夹爪位置 500（0–1000 模拟量） |

```powershell
& $py -I -B -X utf8 apps/experiments/create.py projects/my_pinch --template pinch
& $py -I -B -X utf8 projects/my_joint/run.py --profile mock7
& $py -I -B -X utf8 projects/my_joint/test_task.py
```

`--profile mock7` 也可在创建时指定。joint 使用七轴替身时任务代码保持不变。pinch 会在动作前拒绝错误运动学或夹具。创建后使用 `run.py` 复跑，无需重新生成。已有文件不会覆盖。首次任务失败也保留项目和失败记录。

## 修改和复核

1. 打开生成的 `experiment.json`，选定 `profile` 并修改 `offset_deg`，单位为度。档案名对应 `profiles/<名称>.json`。不支持的后端、额外设备和串口字段会被拒绝。
2. 新研究从 `task.py` 开始，声明 `REQUIRES`。任务通过 RobotPlatform 调用动作，把结构化结果交给 `record`，并返回已核对的反馈。若新增设备能力，同时补充装配逻辑和拒绝测试。不要将实验名称或业务逻辑写回 robot_core。
3. 每次运行有独立的 `runtime_logs/runs/<run_id>/`，先读 `report.md`。只有完整的 `manifest.json` 且 status 为 passed 才可计为成功。退出码 0 表示成功，1 表示失败，2 表示 CLI 参数或比较输入错误，130 表示捕获到中断。
4. 用 `run.py --compare DIR_A DIR_B` 对照两个成功运行目录。只读归档，检查任务、启动器和输入摘要、设备及动作和结果，忽略时间、系统和随机编号。不同返回 1。请保留同一份文件及相同的启动选项，比较按文件字节和数值精确匹配。

## 移植边界

生成项目只依赖标准库及已安装的 robot-core。Windows 离线推荐 [051 的 1.0.2 wheel](../../docs/reviews/R06_WHEEL_WINDOWS.md)，包含 R06 桌高防护修复。046 的 1.0.1 保留作历史对照。可在 Windows 独立 `.venv` 或主仓 msdk 中使用。复制项目时保留 env_guard.py、任务、运行器、测试与配置，另行安装依赖。示例不含权重、真实端口或现役参数。任务文件是普通 Python 代码，只运行可信项目。

## Replay 模板

```powershell
Set-Location C:/Robotic
$py='C:/AGY/Miniconda3/envs/msdk/python.exe'
& $py -I -B -X utf8 apps/experiments/create.py projects/my_replay --template replay
& $py -I -B -X utf8 apps/experiments/create.py projects/my_location --template replay --source runtime_logs/runs/offline_c7e853aa9e2d/normal
& $py -I -B -X utf8 projects/my_location/run.py
```

省略 `--source` 时生成一个 P1 合成样本。显式来源支持以下两种格式。

| 来源 | 复核内容 | 限制 |
|---|---|---|
| P1 合成定位单次记录，含 COMMITTED 和 observation.npz | 从只读快照重算指定像素的基座系表面点，与归档 surface_m 比较，绝对容差 1e-7 米 | 不重跑分割、完整预测器或闭环抓取。失败和中断记录保留原因并拒绝 |
| P2-03 标准 joint 或 pinch 的成功 Mock 运行目录 | 核验来源、摘要、设备、关节目标、步骤、完成与最终反馈 | 不执行源代码或重发动作。自定义动作序列不在本次兼容范围 |

Replay 不接收 `--profile`。保留完整项目副本，包括默认不入 Git 的 recording 目录。对外分享前检查记录中的设备描述、旧任务文本和本机路径。源数据摘要用于发现变化，不验证来源身份。只运行自己信任的项目。独立子进程的检查无法替代系统沙箱。

[048 Mock 验收](../../docs/reviews/P2_03_EXPERIMENTS.md) · [049 Studio 与 Replay 验收](../../docs/reviews/P2_03_STUDIO_REPLAY.md)。Ubuntu 和真实换臂仍待验。
