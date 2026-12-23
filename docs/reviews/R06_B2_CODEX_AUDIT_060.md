# 060 · R06-B2 第一轮独立复核与抓取、采集准备度

2026-12-23 · Codex · Windows msdk · 主仓 HEAD ba76d199bdb30798d84eef0a91ed869ebe8d0c7d 加本机工作树

**退回 Antigravity，B2 不签收。今天不放行机械臂、夹爪运动或真机自动采集。** 保留 057 的 A 离线和 B1 仿真结论。负责人反馈现场条件基本确认，尚无本版本实测。现场条件不能消除下面的软件反例。

## 今天的入口

| 入口 | 证据与决定 |
|---|---|
| 04 / projects/grasp/03_inference_deploy/scripts/run_grasp_pipeline.py | 与 HEAD 无差异。217 行在预览分支前创建原厂机器人，预览也会用相机和串口。254、356–357 行由 execute 决定执行，独立解析两标志可同时为真。271–332 行先发扫描位和开爪目标，随后直接 set_pose 等，绕过 Studio 控制器。中断标志仅预览循环读取，336–344 行执行态 finally 尝试开爪、回零，未见注释承诺的先抬升。禁止用预览名义联机试跑。单列入口整改，参数互斥、统一准入与取消、逐步检查返回、持物和异常退出禁自动运动，独立验证后再评估。 |
| 07 / interactive_hover_console.py 与压触采集 | V6 Mock 退出 6、失败传递 15、任务准入 7 通过。非 Mock 预演仍可能读取设备。adapters/alicia_m.py:193、482 复用控制器，流式提交未传工作区代际。压触采集含控爪和可选退出停泊。均无真机放行。 |
| auto_real2sim/02_safe_auto_capture | run_safe_capture_dry_run.py:163 静态核对执行请求返回 4。motion_backend.py:272 默认锁实际拒绝，假控制器零调用。未来桥接未绑定规划代际且未处理入队 False。保留锁。可做合成或已有数据离线预演，本轮验证 12 组数值规划，未跑整套采集。 |
| 02 / capture_d405_dataset.py | 113 行启动相机，未见机械臂控制。独立相机采图不在本轮设备验收内。可做已有数据回放、离线标注和仿真。 |

## 059 对照与隔离

检查了 058 任务书、059 报告、开发日志、工作树、控制器、队列、反馈、围栏与 UI。初始 git status --short -uall 共 260 行，相对开发归档末次清单多开发报告。含未跟踪控制器及已有安全配置、动力学差异，不能按 HEAD 当作本次增量。保留全部既有内容。056 的 11 份受保护文件前后 SHA-256 一致，也与 059 结束值一致。

每项用独立 msdk -I -S -B -X utf8 进程，工作目录 runtime_logs。controller_baseline 在导入前拒绝硬件库、串口、网络连接和子进程，require_env 校验，连接生命周期仅假 SDK。matrix 复用隔离，限制写入日志区、禁止删除和改名，允许数值 MuJoCo，V4 使用桩及 offscreen，排除原生 SDK 对照与完整 Qt。新探针复用测试夹具，独立编排事件、时钟与判据。未启动现场程序。

- 24 个回归进程退出码均为 0。matrix 均有 BLOCKED []。核心切换 12、Studio 切换 3、调度 8、仿真 5、恢复 18、桌高 11、架构 7、动作 26、退出 12、夹爪 12、队列桥 7、设备要求 11，核心与抓取脚本显示 PASS，V4 11 项。控制器 18/12/44、队列 passed=true 且 loaded/blocked 为空、动力学 1501 帧通过。index 的 queue 尾部 False 是 PowerShell 对单行文本匹配 Ran 的结果，见 queue.txt。050 和 056 摘要均为 a24f63368b166889baec5495006cb4e3ca68f216128821665cf41645f3971e26，054 对照仅 j1_4、j2_4。
- 开发历史 before_fix 的 121/259 帧未独立回滚复跑。本次将同一对照脚本复制到新日志目录运行，两例均首帧后 0 旧帧、回调各一次 False。另写 mit.py 真正 pop 出队后卡住首帧，切换禁入后释放，主动重复结算仍仅一次 False，队列空。0.18 m 违规保持 FAULT，另一例 ACTIVE 拒绝旧代际。无交集拒绝。以上仅对测过的时序成立。

## B2 退修清单

下列均由 check.py 在假驱动或合成状态下复现。期望共同条件为失败保持禁入、无旧帧复活、回调唯一、有界返回，成功仅接收新规划。

| 编号和最小输入 | 实际结果 | 退修要求 |
|---|---|---|
| 01 stale，前样本 100.00，切换 100.10，返回 100.05 | workspace_transition.py:135–143 有前样本就跳过切换时刻判断。ACTIVE，后续请求入队 1 | 同时证明采样晚于切换边界及前样本。时钟域、来源、会话或顺序未知则阻断，补缓存、重复及不可信时间测试 |
| 02 pos，PV 单点已出队，假驱动收帧后卡住，切换阻断后返回 True，速度 0.2 rad/s | 一帧，旧回调 False，但软件返回 ACTIVE。alicia_controller.py:1098 提前快照，1625、1759–1773 取消后跳过在途登记 | 发送可能受理时就保留未决状态，发送退出后重查。未知结果、迟到成功、速度不合格及重连均不得清除风险 |
| 03 nested，待执行命令的取消回调再次切换 | 回调 False 后等 1 秒仍未返回。1091、1107 持切换锁，command_queue.py:287 同步回调重取同一锁 | 用户回调脱离事务锁，显式拒绝危险重入，保障取消、急停和断开可用 |
| 04 fk，FK 结束时注入会话变化和断连 | 1352–1354 持普通锁调用 1025 再取同锁，1 秒后堆栈仍自锁 | 锁内只取状态，失败结算移到锁外，覆盖各返回分支 |
| 05 commit，最后一次检查后、发布围栏前注入断连及会话变化 | 1374–1402 发布新围栏、ACTIVE、motion_enabled=True、队列解锁，connected=False。未证明断连时实际发帧 | 让会话校验、发布与解禁不可被断开穿插，重连后重新验证，检查 reset_for_connect 清阻断问题 |
| 06 studio，巡检完成交给 _handle_scan_done 无交集候选 x=[2,3] | 临时 YAML 重读和管理器均为 bad，控制器仍 old、FAULT，待处理 bad | main_window.py:1942、1963、2007、2136 的框选、自动识别、巡检和删除统一先验证再持久化。覆盖失败、写盘失败、重启和明确重试。禁止写现役文件 |

追加覆盖无代际调用方、custom_task 巡检直接调用固件入口、持物保持、断流、重连和急停竞争。保留 058 范围及禁区，不扩大至 B3/B4 或真机。提交修复前后同输入证据及全量回归后由 Codex 二审。

## B3/B4 的独立阻塞证据

exec_boundary.py 在成功激活合成工作区后，以当前代际提交新路径，经公开 stream_joint_path 入队、pop_next、调用生产 _execute_stream_path，再逐帧用同一候选围栏和 FK 复核。绕开上层规划器检验执行层防线，未运行完整 worker 循环。起点合法，目标不合法。POS 假反馈立即跟随目标。

- B3 MIT 共 261 帧，68 帧违规，首个为第 194 帧，link6 净空 44.55 mm 低于 45 mm，回调 True。1918 限幅至 1966 发送前缺逐帧几何检查。应在首个违规帧之前拒发并失败结算。
- B4 POS 在 1866 降级至末点，唯一目标净空 11.86 mm，回调 True。应拒绝不安全目标和无法证明安全的固件插值。两项均属新请求，不能归因于旧动作取消失败。

未证明物理停稳、固件取消与制动距离、真实设备采样时钟、传感器断流、载荷保持或现场急停效果。未测完整 Qt、Ubuntu、安装包和 P3。后续必须按具体入口独立验收，当前无真机授权。

## 本机复现与证据

根目录 runtime_logs/r06b2_060/。回归 run_a5dc8554bd1541478c90ed500c62887b，入口 entries_585175038cf9486382b37279b486ab71。check、mit、exec_boundary 的 result.txt 依次在 probe_e94c47e6dbed4f70bc00a55ae1fb6964、probe_4d33d4a0890a4990a570dd6a158cf4b0、probe_a490c0d182f1425581a15f5a3b134536。探针正常退出仅说明观察完成，须核对上述结果。依赖本机 p2044_before、历史对照和未跟踪源码。

~~~powershell
Set-Location C:/Robotic/runtime_logs
& ./r06b2_060/run.ps1
& ./r06b2_060/entries.ps1
foreach($n in 'check','mit','exec_boundary'){
    $env:TMP=$env:TEMP=(New-Item -ItemType Directory ("r06b2_060/review_"+[guid]::NewGuid().ToString('N'))).FullName
    & C:/AGY/Miniconda3/envs/msdk/python.exe -I -S -B -X utf8 p202_045/matrix.py "runtime_logs/r06b2_060/$n.py" 2>&1 | Tee-Object "$env:TMP/result.txt"
}
~~~
