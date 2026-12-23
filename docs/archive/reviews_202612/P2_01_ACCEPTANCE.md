# P2-01 独立安装验收

2026-12-20 · 交接 033 → 034 · **Windows 普通安装与 Mock 离线签收**。Codex 经负责人授权完成开发和自复核。见[开发记录](P2_01_DEVELOPMENT_REPORT.md)及[使用说明](../../packages/robot_core/README.md)。

| 平台 | 实测范围 | 结论 |
|---|---|---|
| Windows x86-64，系统构建 22000，Python 3.11.18 | 非可编辑 wheel、源码、临时可编辑安装、主仓回归 | 通过 |
| Linux / Ubuntu | 本机无可用 WSL 发行版，未使用远程主机 | 待验，不计入通过 |

## 发行物和环境

- 本机保留目录 `C:\Robotic\runtime_logs\p201_evidence_gf54mdbu`。`robot_core-1.0.1-py3-none-any.whl` 共 70,725 字节。SHA-256 为 `acc394d6d294e6248168d1a611b63899057b3a3bc894087c3c4d749feb5c311c`。同目录 `evidence.json` 包含完整清单、路径及环境信息。仅核对本次制品，重新构建可能因时间戳产生不同摘要。
- wheel 共 20 个条目，15 个 Python 源文件逐字节核对，4 个发行元数据文件，唯一资源为 `robot_core/profiles/mock_robot_dev.yaml`。未包含现役档案、活动标定、安全限制、临时测试档案或本机端口。额外检查未发现主仓绝对路径或 COM7、COM8、COM9 字符串。
- 构建环境为 pip 24.0、setuptools 84.2.1、wheel 0.48.0、packaging 26.4。消费环境为 pip 24.0、setuptools 79.0.1、robot-core 1.0.1、NumPy 2.4.6、SciPy 1.17.1、PyYAML 6.0.5。`pip check` 无依赖冲突。
- 消费端由临时 venv 的 `python -I -B` 在 `unrelated\nested` 中执行。实际模块为 `C:\Robotic\runtime_logs\p201_l5imxfw9\consumer\Lib\site-packages\robot_core\__init__.py`。临时环境验后清理。未设置 PYTHONPATH，不含主仓 .pth 或源码搜索路径。确认找不到 studio、shared、PySide6、alicia_m_sdk、pyrealsense2。

## 复测结果

1. [安装测试](../../packages/robot_core/tests/wheel_contract.py) **8/8**。验证导入位置、Mock 连接与关节和笛卡尔运动、夹爪与合成触觉抓放、RGB-D、退出、七轴字典换装及停泊、外部档案和同名优先级、缺失及损坏档案、标定隔离、真实组件缺失提示和无隐式串口。原 1.0.0 缺档案及七轴停泊掉轴的反例均已关闭。
2. 单独在另一新环境通过 uv 从同一 wheel 普通安装，从 `C:\` 启动，4、6、7、8 轴均能执行模拟运动，停泊反馈长度匹配。另测临时可编辑安装，能加载开发档案并执行 Mock。msdk 仍指向主仓，现役档案只解析，未创建真实控制器。触觉标定仍指向主仓原文件。假驱动验证未声明排除端口时不会自动探测。
3. [P0 全套离线回归](P0_03D_ACCEPTANCE.md) **210/210**，含静态架构边界 7 项。25 个脚本退出码均为 0，触觉 Mock 自检另计 5 条。ONNX Runtime 提示 CUDA provider 不可用，未验证 GPU。核心源码、配置与新验证脚本摘要在回归前后相同。

## 复现

在主仓根目录用 msdk 启动。下列本地依赖缓存针对本机 Windows Python 3.11。其他环境可省略 `--wheelhouse` 使用可用的包索引，或指定匹配目标系统的本地依赖目录。验证脚本重建全新临时环境，不向开发解释器安装依赖。

```powershell
Set-Location C:\Robotic
$py = 'C:\AGY\Miniconda3\envs\msdk\python.exe'
& $py -B -X utf8 -m packages.robot_core.tests.verify_wheel --wheelhouse C:\Robotic\runtime_logs\p201\deps
if ($LASTEXITCODE -ne 0) { throw 'P2-01 install check failed' }
```

发行物未上传。实际设备、Ubuntu、其他 Python 版本、真实机械臂运动学、标定和安全参数均未验收。真机仍依赖 Studio，P2-02 迁移前先建立 P1 回放保护。
