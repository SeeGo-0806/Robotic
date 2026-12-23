# P2-02 第 3 项 · Synria 60 点触觉离线验收

2026-12-20 · Codex · 交接 040 → 041 · **本批离线签收**。与 [D405 离线签收](P2_02_03_D405_ACCEPTANCE.md) 合并完成第 3 项离线范围。第 4 项、整卡跨批回归、Ubuntu 和真实设备待验。

## 结论与复核依据

以 `C:\Robotic` 本地工作树为准。HEAD 为 `ba76d199bdb30798d84eef0a91ed869ebe8d0c7d`，接手时 `git status --short -uall` 有 175 行，含已有适配器、测试与文档修改。远端历史问题仅用于选择反例。先冻结本地输入、实际运行旧路径，再在同一工作树修改。未切换分支、回退、提交或发布。

证据根目录 `C:\Robotic\runtime_logs\p202_040\`，本机留存，不入库。`before.txt`、`after.txt` 记录状态，`inputs.json` 记录 16 个输入摘要，`final_hashes.json` 记录本卡交付摘要，`audit.txt` 记录保护检查。首次验证及最终验证分别保留。另见 [源码专项](../../packages/robot_core/tests/test_synria_boundary.py)。

| 证据 | 结果 | 证明范围 |
| --- | --- | --- |
| `source_final.txt` | 10/10 | 9 个假 SDK 测试，1 个 Qt 离屏控件和原网格对照 |
| `wheel_final.txt` | 10/10 | 在 Windows 新建环境重复上述 9 个假 SDK 测试，另验 1 个真实缺依赖分支。两批有重叠 |
| `static_final.txt` | 1/1 | robot_core 禁用静态导入检查通过。Studio 白名单从 3 项降至 1 项，余下 `adapters/alicia_m.py → studio.drivers.real_robot_worker` |
| `before_mock.txt`、`after_mock.txt` | 4 组配对 | 旧路径 3 组误报已纠正，1 组有效零值保留 |
| `mapping_before.json`、`mapping_after.json`、`mapping_check.json` | 三份逐字节一致 | 双指各 60 个点位和共 8 组映射输出，限当前版本、输入和分辨率 |

隔离安装凭证 `runtime_logs\p201_evidence_uagim34e\evidence.json`，`scope=synria_only`。`robot_core-1.0.1-py3-none-any.whl` 本次 SHA-256 为 `8284829419af168c169763e4038bfef8df9c1f272377f6feb83ab50602e13d7c`。从 `p201_vravqi1e\consumer\Lib\site-packages` 导入，`pip check` 通过。独立测试断言无 Studio、PySide6、tactile_sdk、serial、synriard、trimesh、matplotlib。仅创建适配器不需要这些模块。缺 SDK 的连接返回失败并指出 tactile_sdk，力特征无效。重建 wheel 时以新生成的凭证为准。

## 本地失读复现与输出约定

单个假左指，首轮分别投喂下表输入，在第二次读取入口用事件暂停线程，读取同一快照和平台力特征。无串口枚举，未发真实归零或运动指令。旧路径把轮询资格当作连接有效性，短帧还会被补齐。改后保留重试，同时逐轮逐指判定。

| 首轮 read_fast | 修改前，在线 / 合计 mN / 特征有效 | 修改后，在线 / 合计 mN / 特征有效 | 当前含义 |
| --- | --- | --- | --- |
| 60 个零 | 是 / 0 / 是 | 是 / 0 / 是 | 有效零读数 |
| None | 是 / 0 / 是 | 否 / 0 / 否 | 无效占位 |
| 3 个 1 | 是 / 3 / 是 | 否 / 0 / 否 | 短帧拒收 |
| OSError | 是 / 0 / 是 | 否 / 0 / 否 | 本轮失读 |

- [采集线程](../../packages/robot_core/robot_core/synria_tactile.py) 与 [适配器](../../packages/robot_core/robot_core/adapters/synria_tactile.py) 独立于 Studio。`running` 表示线程在轮询。`connected_left/right` 表示最后已发布轮次的对应侧成功。仅接收一维 60 点实数数组，转 float32 后必须有限，沿用负值截零。空、长度错误、二维、非数值、NaN、Inf、异常均拒收。拒绝 mN 模式设置时不发布该侧。
- 两侧无效时 `source="disconnected"`、时间戳和 fps 为 0、接收时刻为空、特征 `valid=False`。数组形状保持 60，零填充只作占位。单侧有效时 `source="real"` 是采集通路标签，假 SDK 也走该通路。平台按有效侧计算，失效侧无压力中心。双指准入用 `require_both_fingers=True`，单侧不放行。
- 同地址同端口拒绝。共线分地址轮询，分开保留软件归零偏置。双端口单侧连续失败 25 次停读该侧，另一侧继续，全部停读则退出，恢复被停用的侧需先停再启。验证首帧超时、重复连接不重复开口或归零、停止后晚到读数不能复活旧帧、线程未退出不能再开第二条。低层手工扫描仍保留历史排除列表，适配器默认不扫描，启用自动探测且未给端口须显式提供排除列表。本轮未执行扫描。
- `left_received_at_s/right_received_at_s` 记录成功读取返回后的主机 `perf_counter` 秒数。`timestamp` 与有效帧 `received_at_s` 取较早的有效接收时刻。设备 `sample_time_s=None`。轮询频率、主机处理时间和左右指接收差均不能证明设备同步。读取仍阻塞时上一已发布帧可能变旧，实时任务需检查帧龄。若底层 SDK 自行把错误伪装为完整 60 个有限零值且不给错误标志，上层无法辨别。
- Studio 旧驱动转发到同一类，`robot_pack` 保留总连接位并提供分指位。失效侧清空画布，有效全零正常显示。首次离屏测试 `first_ui_check.txt` 复现从模拟值切到首帧仍显示 0 而期待 1770。修正来源或有效性变化时的刷新，连续同状态帧保留 95 ms 节流。仅验控件和映射，未启动完整工作站。

## 名义坐标与映射复算

[核心映射](../../packages/robot_core/robot_core/synria_mapping.py) 保存左右指各 10 列名义范围，每列 6 点。Studio 继续负责网格、插值和热图。只读本机 synriard 资源 `meshes/Alicia_M_v1_2/follower/Link7.STL`、`Link8.STL`，用模块路径替身定位文件，未载入设备 SDK。网格摘要、逐点坐标、压力数组与热图摘要、总力、峰值、压力中心保存在 JSON。

1. 固定 1.0 mm 分辨率，左右指各输入全零、0 至 59、59 至 0、仅索引 15 为 25 mN。两侧名义坐标均与旧网格计算结果相等。
2. 递增输入合计 1770 mN。左指压力中心约为 (39.881357, 0.507204) mm，右指约为 (39.881357, 0.515259) mm。左右指点位分别核对。
3. 三份 JSON 的 SHA-256 同为 `5FFC03300AAD3314D90666D3345615E66C7408303AC47D63BD8A72460103C3F0`。这是固定输入的算法复现。真实贴片位置、力值精度、动态归零效果、延迟、断线恢复和跨设备同步全部待验。

## PowerShell 复现

主仓现有 msdk 环境、已配置工作区路径、离屏 Qt 与上述网格用于源码测试。隔离测试只从现有离线依赖目录安装。后三条本机复查使用留存脚本和冻结基线，历史失败以修改前日志为准，无需回滚。

```powershell
Set-Location C:\Robotic\runtime_logs
$py = 'C:\AGY\Miniconda3\envs\msdk\python.exe'
$env:PYTHONDONTWRITEBYTECODE = '1'
$env:QT_QPA_PLATFORM = 'offscreen'
$tests = '..\packages\robot_core\tests'
& $py -B -X utf8 "$tests\test_synria_boundary.py" -v
if ($LASTEXITCODE) { throw 'source' }
& $py -B -X utf8 "$tests\test_architecture_boundaries.py" TestRobotCoreArchitectureBoundaries.test_no_new_forbidden_static_imports_in_robot_core -v
if ($LASTEXITCODE) { throw 'imports' }
& $py -B -X utf8 "$tests\verify_wheel.py" --wheelhouse p201/deps --synria-only
if ($LASTEXITCODE) { throw 'wheel' }
& $py -B -X utf8 p202_040/mock_recheck.py
if ($LASTEXITCODE) { throw 'mock' }
$check = "p202_040/mapping_$([guid]::NewGuid()).json"
& $py -B -X utf8 p202_040/mapping_recheck.py $check
if ($LASTEXITCODE) { throw 'mapping' }
Get-FileHash p202_040/mapping_before.json, p202_040/mapping_after.json, $check
```

## 保留项和下一步

受保护的 7 个本轮输入、5 个 D405 文件及此前 59 条保护记录摘要均相符。共用验收脚本增加 Synria 专项，未重跑已签收 D405、P0 或 P1。全仓 `git diff --check` 仍提示接手时已修改的 `07_交互指令视觉悬停_msdk.bat` 第 14 行行尾空格，未改该文件。未连接设备、修改现役标定或安全参数。

下一张 [交接 041](../HANDOFF.md) 仅建议先梳理 P2-02 第 4 项控制器队列、取消、停泊、力控、回调及传递依赖，形成可隔离的离线替身基线。本轮没有迁移控制器，也没有把第 3 项的证据外推为整卡或真机验收。
