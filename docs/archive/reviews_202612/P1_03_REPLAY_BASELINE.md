# P1-03 · 首份只读回放与合成定位误差基线

2026-12-20 · 交接 036 → 037 · Codex 开发与自复核 · **离线验收通过**

## 核心结论

同一算法用同一份输入重算，所有离散判断一致，位姿矩阵、表面坐标和夹宽的最大绝对差均为 0。独立参考点揭示了非零定位误差。以下单位为 mm，偏差为预测抓取中心减参考中心的有符号均值。三维误差为逐点欧氏距离，P95 采用线性插值。

| 预测器 | 有效/参考 | 失败 | 弃权 | ΔX | ΔY | ΔZ | 三维中位数 | P95 | 最大值 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| V6 原俯抓 | 12/12 | 0 | 0 | +0.325 | −0.167 | −0.200 | 0.652 | 0.872 | 0.872 |
| 仅替换 XY 为逐轴中位数 | 12/12 | 0 | 0 | −1.175 | −3.167 | −0.200 | 3.306 | 3.884 | 3.986 |

本组固定缺角掩码下，中位数估计向保留像素密集处偏移。保留原模型、推理配置与 V6 默认预测器。样本仅覆盖一个高度、一个方向、同一种遮缺形状，不能据此推断真机精度、算法普适优劣或抓取成功率。历史 280 对记录缺少配对时序，真实同步与定位误差均未验证。

## 两个分母与独立参考

1. 复算用 [P1-02](P1_OFFLINE_034.md) 的 `offline_c7e853aa9e2d` 六例及 12 个参考例。旧清单按固定 SHA-256 校验，再逐文件读回。每个算法每轮 18 例，13 成功、4 预期失败、0 弃权、1 模拟中断。无目标在 detection 阶段拒绝，零深度、过期和姿态缺失分别为 invalid_depth、stale、invalid_se3，中断发生于 before_location。两次结果比较为每算法 18/18，两算法合计 36 对，未将重复运行当成独立样本。V6 另与六份历史事件比较，两轮均一致。
2. 误差只用预先指定且未参与标定的 12 个规则网格参考点。X 取 298.4、312.7、329.9、342.2，Y 取 −25.4、5.3、38.6，表面高 60.2。参考抓取中心 Z 为 46.2。标注由几何场景定义，不取历史事件、算法输出或被测反投影结果。合成投影直接按 `d=360−Z`、`u=round(48+200(10−Y)/d)`、`v=round(36+200(320−X)/d)` 生成。深度以整毫米量化，25×17 像素矩形左上缺 8×7 像素，所有点条件一致。12 例全部保留分母，缺预测不填零，零有效例的统计为 null。
3. 每个算法在两个无设备的新 Python 进程中单独运行。先冻结输入再评分。比较目标类别、检测索引、步骤、状态和原因，数值按 m、矩阵原值及 mm 分别用绝对容差 1e-7、相对容差 0，拒绝非有限值。相同 V6 感知接口复用已存分割结果，未重新运行神经网络。对照只改变 XY，复用姿态轴、宽度与下探计算。未更改线上注册或默认配置。

## 实现、保护与证据

- [ReplayBackend](../../projects/grasp/03_inference_deploy/scripts/replay_backend.py) 只提供 get_snapshot，恢复关节、夹爪、可选触觉、时间和 RGB-D，状态独立复制，图像与已记录触觉数组不可写。[执行入口](../../projects/grasp/03_inference_deploy/scripts/location_replay.py) 仅允许两种指定实现。子进程阻断设备 SDK 与 Studio 导入、平台与真机适配器构造和连接、VideoCapture、Python 文件写入及默认配置读取。四个子进程计数均为零。这些检查覆盖本路径的 Python 入口，未做系统级设备跟踪。
- [反例测试](../../projects/grasp/03_inference_deploy/scripts/test_location_replay.py) 6/6，包括摘要变化、决策与矩阵差异、只读数组、可选触觉、六次模拟越权调用拦截、写入事件拦截、预测器弃权与无有效样本。记录器 7/7、坐标与时钟 5/5，共 18/18。未修改真实设备和模型。开工时 HEAD `ba76d199bdb30798d84eef0a91ed869ebe8d0c7d`，已有 154 行工作树状态，保留原修改。59 份原记录、配置、模型及受保护文件摘要一致。
- 本地目录以 `runtime_logs/replay/` 为根。首次 `run_b1ce3d55c006/frozen`，批次 SHA-256 `9e00b566cccf19bfc8168f73dbd3462555978c4bcc02ba2768cc621bdcaf0601`。再次用相同冻结输入运行 `run_9ff8df8b02d5`，统计一致。各自含 `summary.json`、`v6/pass_{1,2}.json` 与 `median_xy/pass_{1,2}.json`。清单记录工作树指纹、逐点误差、参考值及耗时。首次 V6 1.079/1.082 秒，对照 1.109/1.059 秒，含新进程启动和 18 例读取。人工准备与开发时间未计。测试和工作树记录在 `runtime_logs/p103_036/`。
- 本机 Windows msdk，Python 3.11.18、NumPy 2.4.6、OpenCV 5.1.0。旧六份记录及依赖位于本地，未提交大文件。以下命令保留原输入和输出。省略 `--batch` 可从已固定的六例生成新的网格目录。

```powershell
Set-Location C:\Robotic\runtime_logs
$py = 'C:\AGY\Miniconda3\envs\msdk\python.exe'
$d = '../projects/grasp/03_inference_deploy/scripts'
$env:TMP = $env:TEMP = 'C:\Robotic\runtime_logs\p103_036'
$env:PYTHONUTF8 = '1'
$env:PYTHONDONTWRITEBYTECODE = '1'
foreach ($f in 'test_offline_location','test_location_record','test_location_replay') {
    & $py -B -X utf8 "$d/$f.py"
    if ($LASTEXITCODE) { throw $f }
}
& $py -B -X utf8 "$d/location_replay.py" --batch replay/run_b1ce3d55c006/frozen
if ($LASTEXITCODE) { throw 'replay' }
```

下一批按路线图 P2-02 第 1 项，只调整 M2 离线数值导入。用本批冻结观测保护预测路径。
