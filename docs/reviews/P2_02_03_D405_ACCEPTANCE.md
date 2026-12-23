# P2-02 第 3 项 · D405 离线验收

2026-12-20 · 039 → 040 · Codex 开发与自复核 · **D405 部分离线通过**。触觉留在同一项的下一批，真实控制器未迁移。未连接任何设备，未使用原生 SDK，未修改现役配置。旧项目的整套验收未重跑。

## 改动与兼容范围

- [底座取流](../../packages/robot_core/robot_core/realsense_d405.py) 负责延迟导入 SDK、采集线程、对齐、滤波、米制深度、内参和反投影。只在明确枚举或启动时尝试加载 pyrealsense2。导入或构造不枚举设备。核心无需 Qt、Studio 或 OpenCV。
- [适配器](../../packages/robot_core/robot_core/adapters/realsense_d405.py) 保持 `realsense_d405` 注册名、逻辑相机名和 `(ok, message)`。构造参数可指定 `serial_number`，选中设备序列号不符时拒绝。首帧等待默认 2 s，要求有限正数。未取得完整帧时失败并请求清理。缺 SDK 时消息指出 pyrealsense2。数据可用性仍要按任务检查。
- [Studio 原入口](../../apps/studio/drivers/realsense_d405.py) 保留 CameraIntrinsics、D405FramePacket、RealSenseD405Worker、单点/ROI 反投影和深度着色。Studio 子类复用同一取流实现，生成原 RGB 伪彩图。核心包直接使用的 packet.depth_vis 为 None。未启动 GUI。静态例外 4 → 3，剩余触觉两处及真实控制器一处。
- 兼容检查使用 10×8、焦距 100、主点 (5,4)、深度 0.375 m、左上角无效像素。着色、像素 (6,4) 反投影、ROI (0,0) 到 (9,7) 三个输出的原始字节摘要与迁移前逐项相同。内参类、着色函数及两个反投影函数的语法树与原 HEAD 相同。

## 断流与时钟

迁移前在内存中放入一份合成包再停止，worker 已离线，适配器和读回帧仍返回 connected=True。`before_cache.txt` 保存该反例。现在停止、断流退出和启动失败均清空缓存。在线同一目标重复连接复用线程，重启须等新首帧。连续三次取流异常或不完整帧结束本轮。若停止等待 2 s 后旧线程仍未退出，保留停止请求并拒绝创建第二个线程。迟到读数不再发布。实际原生 I/O 长时间阻塞、拔插与资源释放仍待真机验证。

| 证据 | 定义及限制 |
|---|---|
| `D405FramePacket.color_stamp / depth_stamp` | 对齐前分别读取原始 SDK 帧的 `get_timestamp()` 数值和 SDK 声明的域。原样保留，不换算到主机时钟。缺字段或读失败留空。域由设备与 SDK 决定 |
| `received_at_s` | 主机 `perf_counter` 秒数，在等待帧集合返回后记录，先于对齐和滤波。适配器传给 CameraFrame，快照保留该接收时刻 |
| `timestamp` 与 FPS | 主机处理后单调时间和据此计算的输出速率，保留旧 UI 判新与帧龄语义。两主机时间之差仅反映本机处理间隔 |
| `sample_time_s / clock_domain` | 标准帧继续为 `None / unknown`。没有曝光时刻、配对和时钟变换证据，未推断真实同步。未使用旧归档估算设备精度 |

## 验收证据

本机 `C:\Robotic`，HEAD `ba76d199bdb30798d84eef0a91ed869ebe8d0c7d`，Windows msdk。工作树起始 171 行，含既有 D405 适配器改动，保留旧序列号转发和缺依赖诊断。`runtime_logs/p202_039/` 保存 `before.txt`、`after.txt`、`inputs.json`、`final_hashes.json` 和以下日志。旧受保护清单 59 份及本批额外核对的 6 份文件摘要未变。

| 检查 | 结果 |
|---|---|
| `before_isolated.txt` | 迁移前同时屏蔽 Studio 和 SDK，适配器在 Studio 导入处失败 |
| [专项测试](../../packages/robot_core/tests/test_d405_boundary.py) · `source.txt` | 11/11。10 项伪 SDK 测试和 1 项 Studio 原入口兼容测试 |
| `static.txt` | 只执行更新后的底座禁止依赖检查，1/1 通过 |
| `wheel.txt` · `runtime_logs/p201_evidence_77vgob9e/evidence.json` | 新建 Windows 干净环境、离线普通安装，限定 d405_only，11/11，pip check 通过。10 项伪 SDK 重复验证，另 1 项验证真实缺包行为。两套数字不相加 |
| `audit.txt` | 旧几何和着色输出、语法树及保护文件核对通过 |

伪 SDK 输入为 RGB8 (8,10,3)，Z16 (8,10)，原值 750，比例 0.0005，含一个零像素。核对对齐目标、空间滤波和补洞调用顺序、缓冲区独立性、浮点深度、内参畸变、序列号和独立时间域。假滤波器透传，不证明原生滤波质量。全零深度时彩色流可在线，要求有效深度的任务拒绝该帧。异常覆盖无首帧、取流超时、残缺帧、尺寸或类型错误、设备不符、无效比例、占用、降级、停流和迟到回读。

首轮 `first_check.txt` 中中心深度断言过严。旧算法和新算法均得到 375.0000305 mm。最终测试逐元素精确对照旧 float32 深度数组，标量与名义 375 mm 的容差为 0.0001 mm。未改变比例或滤波参数。

本次试验 wheel 沿用版本 1.0.1，SHA-256 `045a01af66bc7b8dda2d511bd31aabcff2d894487d8e39db9579ca2b9d6b4081`，未发布。消费者无主仓路径、Studio、OpenCV、PySide6、原生相机 SDK 或机械臂 SDK。验证器只复制测试脚本到隔离目录，包从 site-packages 导入。

## 复现命令

使用本机 wheel 缓存。测试自身注入假 SDK，原生依赖缺失的检查在隔离环境执行。勿以实际设备启动脚本替代。

```powershell
Set-Location C:\Robotic\runtime_logs
$py = 'C:\AGY\Miniconda3\envs\msdk\python.exe'
$t = '../packages/robot_core/tests'
$env:TEMP = $env:TMP = 'C:\Robotic\runtime_logs\p202_039'
$env:PYTHONUTF8 = '1'
$env:PYTHONDONTWRITEBYTECODE = '1'
& $py -B -X utf8 "$t/test_d405_boundary.py" -v
if ($LASTEXITCODE) { throw 'D405 source' }
& $py -B -X utf8 "$t/test_architecture_boundaries.py" TestRobotCoreArchitectureBoundaries.test_no_new_forbidden_static_imports_in_robot_core -v
if ($LASTEXITCODE) { throw 'D405 imports' }
& $py -B -X utf8 "$t/verify_wheel.py" --wheelhouse p201/deps --d405-only
if ($LASTEXITCODE) { throw 'D405 wheel' }
```

## 结论边界与下一步

未验证 Ubuntu 安装、原生相机及 USB 行为、硬件帧率、真实时钟同步、真实定位精度和实际 Qt 交互。未处理 07 的现场现象。若单独撤回，仅恢复本批 D405 模块、对应兼容入口和相关测试修改，保留此前的底座、控制器与所有现场文件。

下一批按交接 040 处理 Synria 触觉。先用录制或合成字节核对左右手映射、帧格式、时间、超时与重连，保持串口和设备断开，继续保留 Studio 呈现与兼容入口。
