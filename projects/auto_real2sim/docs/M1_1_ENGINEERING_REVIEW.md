# auto_real2sim M1.1 复审 · 2026-12-16

**结论：暂缓冻结 camera_profile.yaml v1.1。** 可用副本开发 M2 离线回放与仿真。现有 READY 文件仅用作离线样例，尚不足以证明相机和安装版本与历史手眼样本一致。

## 已验证的进展

在 01_camera_calibration 使用 msdk 执行 python -B -m unittest discover -s tests -v，12 项通过，无跳过。上一轮版本、非有限值、标定布尔值和坐标系冲突反例已被测试覆盖。工作台导入比此前严格，原子替换失败恢复、四角误差、畸变回归均通过。

重新求解 10 组历史数据得到 HORAUD，原点 4.03 mm，四角 4.30 mm，留一 5.50 mm，最差 #4 为 8.95 mm，失败 0 次。按默认 RGB-D 检查加载 m1_1_verify_health、m1_1_verify_handeye、m1_1_verify_ready，依次为 BLOCKED、BLOCKED、READY。上述结果与提交说明相符。本轮没有连接硬件或写入共享配置。

## P0 · 写回可以把新矩阵留在旧设备名下

位置为 scripts/run_camera_calibration.py 228–244 和 calibration/profile_io.py 707–768。CLI 打印 BLOCKED 后仍会执行显式请求的同步。写回函数仅当双方序列号都非空时比较，且会沿用原记录中的非空身份字段。原子写入只能保证文件完整。

复现仅用临时目录。读取 m1_1_verify_handeye/camera_profile.yaml，创建模拟 wrist_camera，serial_number 设为 OTHER，mount_id 和 mount_revision 设为 OLD，T_link6_cam_cv 设为空列表。调用 sync_profile_to_workbench，未开启换机选项。调用成功，矩阵变为四行，身份仍为 OTHER、OLD、OLD。即使没有真实硬件，也能验证这一错配。

修复验收：在同步函数内独立检查外参来源与完整绑定，核对相机、外参、安装记录、目标记录。缺失或冲突时拒绝，目标逐字节不变。显式换机也必须提供完整的新身份，并一并替换旧标定指标。腕部和外置都应覆盖。写回外参可独立于任务是否需要深度。

## P0 · 离线样本可被绑定到任意基准相机

位置为 calibration/hand_eye_solver.py 366–383、scripts/run_camera_calibration.py 156–225 和 calibration/profile_io.py 536–555。历史样本仅含位姿、关节、来源和重投影误差。求解入口把基准配置的序列号赋给新外参，然后用同一个序列号验证。

复现：把 m1_1_verify_health 的副本中 camera.serial 和 device_id 都改为 OTHER。用该临时副本作为 --base-profile，原始 hand_eye_samples.json 作为 --from-json，模式 eye-in-hand，输出到临时目录，省略安装参数。实测得到 READY、binding_status=bound，安装位和版本均为空。此例证明存在错误接受路径，不能据此断定原始相机已换机。

修复验收：采样时保存设备、安装位、安装版本、构型及内参指纹，与样本文件哈希关联。求解时核对独立来源。历史无身份样本默认允许复算归档，恢复绑定需要可追溯的人工核验记录或重新采样。单靠 --base-profile 或命令行标签不能证明样本来源。

## P1 · 读取器会替缺失字段生成可通过准入的值

位置为 calibration/profile_io.py 335–405、449–460、499–571。以 m1_1_verify_ready 为基准，每次只改下表一项，再执行 CameraProfile.from_dict 和 validate_profile_for_capture。

| 变更 | 实测 | 应有结果 |
| --- | --- | --- |
| mount.mount_revision 改为 other，外参保持原版 | READY | 拒绝版本冲突 |
| mount.binding_status 改为 unbound | READY | 拒绝未绑定 |
| camera.serial 清空 | READY | 拒绝缺少 RealSense 身份 |
| extrinsics.mount_id 和 mount_revision 同时清空 | READY | 拒绝缺少安装信息 |
| mount、stream、depth 分别置 null，或 depth 改成字符串 bad | 均 READY | 缺失时禁止准入，类型错误拒绝解析 |
| stream.fps 改为 -1 | READY | 拒绝非法帧率 |
| 原点和四角 RMSE 同时置 null | READY | 按标定来源声明必需质量字段，缺失时不得静默跳过质量检查 |
| depth.available 设为 false | 默认检查 BLOCKED，两个 CLI 的传参方式得到 READY | RGB-D 任务固定要求深度 |

建议把新建配置的便利默认值与反序列化分开。存档缺失字段保留未知状态。scripts/check_hardware_health.py 274 和 scripts/run_camera_calibration.py 231 应由任务指定 require_depth，不能让输入数据自行降低要求。显式区分单目和 RGB-D 检查结果。

## P1 · UVC 端点身份仍依赖索引排列

cameras/uvc_adapter.py 91–139、229–250 把 OpenCV 索引直接映射到 SetupAPI 列表同一位置，有路径就标 verified。列表等长也不能证明逐项对应，且探测只检查有没有超出端点数的成功索引。现有去重测试没有证明本机两套枚举顺序一致。此项为源码风险，未实测本机设备错配。

补测同数量反序、某个索引打开失败、切换后端和重新插拔。通过实际采集后端的设备路径对应容器；没有可靠映射时保留诊断但禁用自动选择。

## P1 · SHA-256 的输入语义需在冻结前明确

calibration/profile_io.py 490–497 对路径计算文件字节，对对象计算排序 JSON。同一份 ready 文件，两种调用的摘要前缀分别为 c9ebedda740c6b63 和 7a6407e965226b66。建议 capture_manifest 固定使用原始快照字节，另设独立命名的语义摘要。测试写出、重读和下游核验一致，文件变化后失配。

## 下轮验收

优先补两个 P0 的负例并验证临时工作台不变，再补准入表和索引错序测试。使用可核验来源的合成样本做 READY 正例，旧无绑定数据继续供回归。以上通过后再评估契约冻结，真机运行另行验收。
