# 049 · P2-03 Studio 新建实验与只读 Replay

2026-12-21（东京） · Codex 开发复核 · **签收 Windows 离线范围**。延续 [048](P2_03_EXPERIMENTS.md)。[使用说明](../../apps/experiments/README.md) · [主页预览](../../runtime_logs/studio_offline_ax53u1j0/home.png) · [两个可移植示例](../../runtime_logs/p203_048/P2_03_Replay.zip)

## 从主页到报告

在 Studio 主页右上角点「＋ 新建离线实验」，填名称并选目录（默认 projects），选择「只读回放 · Replay」与「内置合成观测」或「已有运行目录」，创建并查看报告。已有记录选到单次运行目录。joint 和 pinch 保持原有 Mock 流程。

- `apps/studio/ui_qt/home_page.py` 挂载 `experiment_panel.py`。QProcess 异步调用 `apps/experiments/create.py`，运行中禁止重复提交。主窗口与设备初始化未改。Qt 离屏实例化真实主页，调用真实生成器，拦截外部打开报告动作。未启动完整 Studio 或验证现场显示。
- 生成器仅复制允许的记录文件到独立项目的 `recording/`，保留父运行编号、输入摘要与来源。禁止覆盖已有项目或把项目建在输入内部。未指定来源时生成合成观测，指定来源失败时拒绝替换。生成后用项目自身的 `run.py` 复算，输出独立目录，最后发布清单。`--compare` 检查两次结果与输入身份。
- `apps/experiments/templates/replay.py` 复用 P1 记录校验与定位计算。`projects/grasp/03_inference_deploy/scripts/replay_snapshot.py` 承载只读后端，原 `replay_backend.py` 保留导入兼容。P1 从记录像素复算基座系表面点，容差 1e-7 m。Mock 档案核对有序步骤和反馈，不执行动作。`replay_worker.py` 以 -I -B 子进程运行，限制设备导入、平台实例化、文件写入和再启动进程。此保护仅用于受信任实验代码的误调用检测，不提供操作系统沙箱。

## 复现与证据

主仓 `C:\Robotic`，HEAD `ba76d199bdb30798d84eef0a91ed869ebe8d0c7d`。验收对象包括本地未提交改动。证据目录 `runtime_logs/p203_048/`（下称 Y，沿用启动时目录名）。`before.txt` 221 条，`resume.txt` 225 条，含巡查和在制文件。`inputs.json` 为初始摘要，`after.txt` 与 `final_hashes.json` 保留收尾状态。未提交或清理既有工作。

[完整 PowerShell 命令](../../runtime_logs/p203_048/commands.ps1.txt) 按本机执行顺序整理，使用新输出目录。用全新 PowerShell 7 会话执行，保留本机 046 wheel、依赖缓存、048 样例、P1 记录和 `runtime_logs/p202_045` 隔离脚本。运行编号和新包摘要可变化。最小复查如下。

```powershell
Set-Location C:/Robotic
$v=(Resolve-Path runtime_logs/p203_048/.venv/Scripts/python.exe).Path
$p='runtime_logs/audit_'+[guid]::NewGuid().ToString('N')
& $v -I -B -X utf8 apps/experiments/create.py $p --template replay --source runtime_logs/runs/offline_c7e853aa9e2d/normal
if($LASTEXITCODE){throw 'create'}
& $v -I -B -X utf8 "$p/run.py"
if($LASTEXITCODE){throw 'run'}
$r=Get-ChildItem "$p/runtime_logs/runs" -Directory
if($r.Count -ne 2){throw 'runs'}
& $v -I -B -X utf8 "$p/run.py" --compare $r[0].FullName $r[1].FullName
if($LASTEXITCODE){throw 'compare'}
```

| 实测 | 结果与证据（相对 Y） |
|---|---|
| 独立安装 | `runtime_logs/p201_evidence_xzz1bo3u/robot_core-1.0.1-py3-none-any.whl` SHA256 `c77b978decc9773a7dac3545d225291f2d69d17a4b77d412a7c790adfc0e7909`。新 venv 仅用本地缓存，pip check 通过。`install.txt`、`pip_check.txt`、`origin.json` 确认 core 来自 venv，无工作区注入、Studio、PySide6、cv2、MuJoCo 或所查设备 SDK。图形测试另用 msdk |
| 模板回归 | [干净环境](../../runtime_logs/p203_048/final_clean.txt) 与 [msdk](../../runtime_logs/p203_048/final_msdk.txt) 各 25/25，同一套 15 项原模板与 10 项 Replay。覆盖损坏 NPZ、摘要变化、重算摘要后篡改表面点或反馈、失败源、模式混用、隔离拒绝、搬迁和比较 |
| Studio | [离屏 Qt](../../runtime_logs/p203_048/qt_final.txt) 5/5，含非法名称和缺来源。离屏预览注册本机字体 |
| P1 兼容 | `test_offline_location.txt`、`test_location_record.txt`、`test_location_replay.txt` 共 5+7+6=18/18。`replay/run_b1ce3d55c006/frozen`（相对 runtime_logs）18 条，v6、median_xy 各两遍，rows 和 batch 与历史一致，硬件调用 0。[对照](../../runtime_logs/p203_048/replay_compare.txt) · [新汇总](../../runtime_logs/replay/run_ccd3e55c1ec3/summary.json) |
| 相关底层 | `test_robot_core.txt`、`test_architecture_boundaries.txt`、`test_action_result.txt`、`test_device_requirements.txt`、`test_shutdown_policy.txt` 分别 3、7、26、11、12 项，共 59/59，隔离日志 BLOCKED 为空 |

## 真实 CLI 与独立输入核对

干净环境建项目并首跑，msdk 另起进程复跑，再用干净环境比较。`create_*.txt`、`dev_*.txt`、`match_*.txt` 中 demo、normal、joint、pinch 四组均 match=true、差异为空、动作和硬件调用均 0。

- demo 为内置合成观测。normal 来自 `runtime_logs/runs/offline_c7e853aa9e2d/normal`，[定位报告](../../runtime_logs/p203_048/replay_normal/runtime_logs/runs/1530137a7afc43a98286a2fb1de16052/report.md) 中像素 (56,32) 得约 (0.326, −0.002, 0.060) m。
- `runtime_logs/p203_047/{joint,pinch}_demo/runtime_logs/runs/` 下分别取 `777e155c64ef4d00aefcc6cb5c597729`、`75f2f0cbdb2c4553b4b40d5f2f62dc42`。[夹取报告](../../runtime_logs/p203_048/replay_pinch/runtime_logs/runs/fa3a7907f85444f2b572c4ce4f967edd/report.md) 复核两步。
- 同一 P1 目录的 stale、operator、no_depth、no_pose、no_target 全部退出 1，清单 failed，保留原因，动作 0。`p1_hashes.json` 的 36 份文件包含在 [48 份输入摘要](../../runtime_logs/p203_048/sources.json) 中，前后均一致。
- ZIP 含 normal 和 pinch 两个独立项目共 30 文件，排除运行日志及环境，SHA256 `26887554cb518f51974265a7d96c63beaf7a692d7809847572304aa2ede51ead`。解压到 relocated 后两例复跑、比较与 test_task 均通过，见 `zip.txt`、`zip_compare_*.txt`、`smoke_*.txt`。运行仍需 Python 与依赖。

[本周巡查](../../architecture_reviews/2026/2026-12-21.md) 的 R07 在上述离线范围闭合。**R06 桌高检查仍开放**，恢复现场前须独立验证异常标定能阻断动作。未改现役参数。合成定位一致性不证明真实精度、传感器同步或完整 V6 推理，Mock 不能证明夹爪执行。原生 Ubuntu 24.04、实际 SDK、真实换装与性能待验，P3 暂缓。下一步保留这批项目及结果供获准后跨系统比对。
