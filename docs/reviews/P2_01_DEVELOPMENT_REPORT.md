# P2-01 · robot_core 普通安装开发记录

2026-12-20 · 交接 033 · Codex 开发。范围为核心包打包、档案查找、环境隔离、Mock 维度与安装验证。真实驱动的六处 Studio 依赖仍按 P2-02 排期。

## 修改前复现

在临时源码目录构建 1.0.0，普通安装至新 venv，清除 PYTHONPATH 并使用 `python -I`。导入落在该环境的 site-packages，`from_profile("mock_robot_dev.yaml")` 却去 `site-packages/configs/profiles` 查找，抛出 FileNotFoundError。改用七轴字典可以连接，`safe_park()` 返回 True 后却只有六个关节位置。两项均由安装验证覆盖。

## 实现及兼容性

- [pyproject.toml](../../packages/robot_core/pyproject.toml) 升至 1.0.1。将现有 configs/profiles 映射到 robot_core.profiles，显式选择 mock_robot_dev.yaml。源码与发行包共用一份 Mock 文件，未复制实验室档案。
- [platform.py](../../packages/robot_core/robot_core/platform.py) 保留公开 Path 常量 PROFILES_DIR 与字典入口。安装包优先自身资源，开发目录保留旧路径。按名称加载时默认档案优先，显式路径只读取指定文件。原来依赖当前目录覆盖默认名的调用请改用绝对路径或带目录的相对路径。无效 YAML 顶层结构给出明确错误。
- [force_control.py](../../packages/robot_core/robot_core/force_control.py) 依据源码工作区布局确定原标定位置。独立环境无默认写入位置，保存必须提供 yaml_path。未改活动标定、真实安全配置或控制参数。
- [适配器](../../packages/robot_core/robot_core/adapters/) 取消 Alicia-M 隐式串口和 Synria 机器专用排除列表。仅在没有左右端口且启用探测时要求显式 exclude_ports。现役档案已有端口。Alicia-M、D405、Synria 缺 Studio 时给出组件提示。Mock 初始及停泊状态按自由度截取或补零，拒绝非正自由度。
- [验证入口](../../packages/robot_core/tests/verify_wheel.py) 用两个临时环境分别构建和普通安装，核对发行文件内容并运行[消费端检查](../../packages/robot_core/tests/wheel_contract.py)。主仓环境只负责调度。临时目录自动清理，证据单独保留。

回退时同步撤回本轮打包配置、路径和适配器增量，保留原有 P0 实现与工作区其他修改。已部署的旧版需要显式提供外部 Mock 档案，七轴停泊维度问题会复现。见[验收与环境清单](P2_01_ACCEPTANCE.md)。
