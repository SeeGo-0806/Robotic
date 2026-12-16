# auto_real2sim · M1 工程评审

2026-12-16 · 结论为 M1 离线功能通过，建议暂缓冻结契约 1。可并行做 M2 离线回放和仿真。未接入硬件，未复测帧率、串口、深度有效率或实际空间精度。

## 1. 配置可以归档，能否用于巡拍需另行判断

在 01_camera_calibration 下用 msdk 运行 python -B -m unittest discover -s tests，8/8 通过。以 workspace_runs/m1_verify_health/camera_profile.yaml 为基准，逐个在内存中替换字段后调用 CameraProfile.from_dict，发现下列输入都能通过。

| 单项改动 | 当前结果 | 冻结前验收 |
| --- | --- | --- |
| schema_version 改为字符串 99 | 接受 | 拒绝未知版本，历史缺版本走显式迁移 |
| intrinsics.fx 改为 NaN | 接受 | 焦距、主点、畸变系数均检查有限性 |
| eye_in_hand 的 parent_frame 改为 base_link | 接受 | 按构型校验父系和变换键，禁止冲突 |
| extrinsics.calibrated 改为字符串 "false" | 被转为 True | 内外参都只接受布尔值，缺失时不得认定已标定 |

位置见 calibration/profile_io.py 的 from_dict、validate 和 cameras/base.py 的 CameraIntrinsics.from_dict。必须在类型转换前校验原始值。

另设 M2 输入检查。workspace_runs/m1_verify_handeye 使用占位内参，外参虽标记已标定，仍应拒绝用于巡拍。离线求解和单目预览继续允许归档。要求深度的任务须检查深度可用性、实际流分辨率、深度单位、对齐目标和光学系。以米为单位的 depth_m 不得再次乘原始深度比例。

在 1.1 明确设备与安装标识、标定来源、实际流参数、深度语义及有效范围来源。将运行时曝光、帧时间戳及时间基准写入 capture_manifest，绑定所用 profile 的哈希。保留唯一权威 T_parent_cam_cv，在 MuJoCo 加载端转换轴向并测试，无需存第二份可独立修改的矩阵。

## 2. 设备身份与 UVC 去重

scripts/check_hardware_health.py 约第 181 行启用 --import-workbench 后，首台满足条件的 RealSense 即可继承腕部外参。改为核对序列号、安装位置及安装版本。旧记录无绑定时只做体检，保留未绑定原因。增加双机枚举顺序互换、同型号换机、同机重装测试。

cameras/uvc_adapter.py 的 probe 只有索引和生成的设备名。优先按 Windows 设备容器或可验证的设备路径与序列号关联，多端点保留诊断记录。VID 8086 只作提示。无法匹配时显示疑似重复并禁止自动选为主相机。现有数据不足以认定 uvc:1 是 D405。

calibration/profile_io.py 仅导入腕部外参，外置相机写回会整体替换同键记录，safe_dump 也不保留原注释。将兼容性声明限定为已测试字段。写回前验证设备身份，按字段合并，补外置相机未知字段往返测试和失败恢复测试。

## 3. 手眼误差

calibration/hand_eye_solver.py 第 328 行按已舍入的 (rmse_mm, rot_std_deg) 排序，旋转只在位置打平时生效。保留旧指标作回归，增加四角联合误差，先并列报告。使用实际板坐标定义的四角，5×7 格、格长 30 mm 对应 150×210 mm，勿混用纸张边缘。腕部相机映射到基座系，固定相机映射到随板运动的法兰系。

对每个角分别求跨姿态均值，再对全部姿态和四角的三维距离平方取平均并开方。用未舍入值排序。另做留一姿态复算，用训练集角点均值评价留出帧，记录最差姿态及求解失败次数。历史 4.03 mm 表示样本内闭环离散度，无法据此确定绝对定位误差或安全余量。

## 4. D405 反投影抽查

使用 m1_verify_health 的 640×480 彩色内参和原始五系数。横纵坐标分别在 [0,639]、[0,479] 等距取 33×25 点。用 pyrealsense2 2.59.2 的 inverse_brown_conrady 和 rs2_deproject_pixel_to_point 在 Z=1 m 求射线。与 OpenCV 5.1.0 undistortPoints 的归一化坐标比较，二维差的范数乘 320，得到 Z=320 mm 平面上的横向差。

| OpenCV 输入 | RMS (mm) | 最大差 (mm) |
| --- | ---: | ---: |
| 原五系数 | 0.00715 | 0.02065 |
| 忽略畸变 | 2.60314 | 5.68854 |

结果仅说明本机两种实现对该组参数的数值一致性。保留原模型和系数，按设备、分辨率、SDK 版本做回归。当前 cameras/base.py 的 to_dist_coeffs 未区分模型。未知模型应显式拒绝或转换。PnP 另用实拍板验证边缘重投影，TSDF 另验深度对齐、遮挡和无效值。参考 [RealSense 投影与反投影说明](https://github.com/realsenseai/librealsense/wiki/Projection-in-RealSense-SDK-2.0)。

## 5. M2 开工顺序

1. 先补上述配置反例和错机绑定测试，再修读取及导入逻辑。让不合格配置在加载运动模块前退出。
2. 离线回放 RGB-D 与对应位姿，验证坐标链、桌面拟合和失败处理。缺深度、时间错配、无可靠平面时停止生成可执行计划。
3. 以 16～24 个候选视角做默认 dry-run。读取主仓唯一 hardware/configs/safety_limits.yaml，核对 MuJoCo 全轨迹和视角间过渡，保存每个拒绝原因。配置缺失、仿真失败或无可用路径均停止。离线通过后单独评审真机准入。
