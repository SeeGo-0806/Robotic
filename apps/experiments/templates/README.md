# 离线机械臂实验

在安装了 robot-core 1.0.2 的 msdk 或独立 .venv 中运行。1.0.2 包含 R06 桌高防护修复。

```console
python -I -B -X utf8 run.py
python -I -B -X utf8 test_task.py
```

每次执行在 `runtime_logs/runs/<run_id>/` 下生成独立记录，打开 `report.md` 查看结果。只有 `manifest.json` 中 status 为 passed 才算通过。无清单或清单损坏的运行视为不完整。

只读比较两个已保存的成功目录可运行 `python -I -B -X utf8 run.py --compare DIR_A DIR_B`。将 DIR_A、DIR_B 分别换成完整运行目录。返回码 0 表示归档内容与动作反馈匹配，1 表示有差异，2 表示输入缺失、摘要不符或运行未通过。请保留相同的项目文件字节和启动参数，比较不读取当前任务和配置，不比较平台、时间、运行编号及动作编号。

## Replay 项目

`experiment.json` 的 mode 为 replay 时，运行器用独立进程复算 `recording/` 中的只读副本。location 复算归档像素的基座系三维表面点（米），trace 核对历史 Mock 步骤和最终反馈。不会重发动作。来源记录或摘要异常时请重新检查原始输入，不要覆盖归档。迁移时带上 recording 目录，它默认不进 Git。此模式不可使用 --profile。

## Mock 项目

- `experiment.json` 设置默认档案和角度（度）。`python -I -B -X utf8 run.py --profile mock7` 仅本次覆盖档案。
- `profiles/mock6.json` 绑定六轴和并联夹爪，`mock7.json` 换用七轴模拟器。可复制为新的英文字母开头的档案，更改逻辑设备绑定。禁止配置串口或 SDK。
- `task.py` 声明设备要求及成功判据。joint 可换轴数，pinch 依赖固定六轴模型与并联夹爪，选 mock7 应在连接前失败。500 表示模拟夹爪 0–1000 位置值，不代表已抓住物体。
- 仅运行可信项目。自定义 Python 任务有普通本地脚本权限。不要在任务中接入真机、写密钥或修改标定。迁移时复制整个项目的代码、档案和说明，另行安装依赖，不要复制虚拟环境。
