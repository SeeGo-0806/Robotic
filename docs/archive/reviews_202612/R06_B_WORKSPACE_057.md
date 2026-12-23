# 057 · R06-B1 工作区切换与旧轨迹撤销

2026-12-23 · Studio 仿真工作进程离线自测通过，待独立复核。R06-B 整体未签收。[R06-A 正式离线签收](R06_A_ACCEPTANCE_057.md)另记。

## NEW-54-02 复现及改动

[修复前脚本](../../runtime_logs/r06_057/before.py) · [修复前日志](../../runtime_logs/r06_057/before.txt)。冻结模型及合成桌高，仅在内存切换。第一组从 0 切至 0.18 m，原轨迹剩余 605/605 个指令点不合规。第二组 ready 到 Home，切至约 0.190856 m，当时余量仍有 33.14 mm，剩余 1188 个参考点中 328 个不合规。原脚本断言缺陷存在，只可用于旧实现。

[sim_workers.py](../../apps/studio/sim/sim_workers.py) 在单个仿真工作线程处理 set_active_workspace 消息时，先清除同步轨迹、旧预览、拖动和力控目标，再复用 SafetyGuard 核对工作区交集、实测起点、五点净空和夹持中心。有效则以测量值重设关节和夹爪目标，旧目标不会继续执行。无效则暂停仿真积分，持续报告 workspace_fault，暂停期间运动请求丢弃。重新提交有效工作区并通过当前状态检查后，必须另发运动请求。急停、退出和只读镜像仍可处理。重复提交相同工作区也会撤销旧目标。若实测状态持续越界，切换并不能自动脱困。

[main_window.py](../../apps/studio/ui_qt/main_window.py) 中队列满时保留最新待发工作区，轮询时重试，等待期间拒绝新的仿真运动请求。一般消息满队列时直接返回失败，不再挤出旧消息。保留急停优先路径，若急停挤出工作区则只重试最新工作区。入队成功不是工作进程确认。旧轨迹失效的边界是工作线程消费切换消息，尚未覆盖消息在队列中滞留的时间。

## 复测

| 测试 | 结果 |
|---|---|
| [无窗口仿真工作进程](../../apps/studio/tests/test_workspace_transition.py) | [5/5](../../runtime_logs/r06_057/test_workspace_transition.txt)。当前已越界、当前仍安全、直接目标、非有限桌高、不相交工作区。故障暂停、恢复不重放及新请求通过 |
| [工作进程轨迹日志](../../runtime_logs/r06_057/worker_final.txt) | 实际运行 mujoco_sim_worker，替换场景输入与消息源，关闭图形和真实时间等待。切换在第 4 帧注入。越界组时间保持 0.064 s，复核后继续。合规组目标重置为测量值，未加载新请求前无旧轨迹 |
| [界面调度](../../apps/studio/tests/test_studio_motion_gate.py) | [8/8](../../runtime_logs/r06_057/test_studio_motion_gate.txt)。包含满队列重试、急停挤出时保留最新工作区、教程拒绝不误报 |
| [跨阶段回归](../../runtime_logs/r06_057/regress.txt) | 056 完整离线回归通过。未修改 robot_core、现役标定或安全参数。11 个硬件输入摘要一致 |

两组修复后测试使用完整仿真循环，在运行 4 帧后切换。修复前使用提取的活动分支，运行 1 个插值点后切换。两者比较撤销和锁存行为，不能把样本数当作逐帧等价对照。

~~~powershell
Set-Location C:/Robotic
$py='C:/AGY/Miniconda3/envs/msdk/python.exe'
$env:TEMP=$env:TMP=(New-Item -ItemType Directory ('runtime_logs/b057_'+[guid]::NewGuid().ToString('N'))).FullName
Set-Location runtime_logs
foreach ($case in 'apps/studio/tests/test_workspace_transition.py','apps/studio/tests/test_studio_motion_gate.py','runtime_logs/r06_057/worker.py') {
    & $py -I -S -B -X utf8 p202_045/matrix.py $case
    if ($LASTEXITCODE) {throw $case}
}
~~~

要求每个隔离结果包含 BLOCKED []。完整回归与包核对见 A 签收报告。测试依赖本机 p2044_before 和旧审查输入。未运行完整 Qt、真实设备、原生 SDK I/O、Ubuntu 或 P3。

## 下一项

真实控制器与界面共享安全对象，仿真撤销不会取消已经提交的真机指令。下一步只用假驱动和可控并发验证切换期间禁入、队列和在途动作撤销、取消未确认不切换、反馈失读不恢复及旧回调不可报成功。随后核对 MIT 流式与 POS 降级实际发帧边界。未证明已发送固件运动可立即停止，不可据本轮结果放行真机。
