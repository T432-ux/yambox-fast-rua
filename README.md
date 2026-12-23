# YAM Box 02 × Fast-RUA

从 [Agent-RUA](https://github.com/T432-ux/agent/tree/f5d0557619467b5b6586622957e66931dcb246cb) 独立出来的真机实验工程。包含顶视、左腕和右腕三路 RGB-D 观测，Fast-RUA 视觉决策，抓取反馈与轨迹研究代码，以及 2026 年 12 月 21 日的实验样例。

**默认离线启动。** 打开后就能查看已保存的彩色和深度画面，点击像素可读出沿光轴的距离。浏览器只提供观测功能，不提供使能、移动或复位接口。

```bash
gh repo clone T432-ux/yambox-fast-rua -- --recurse-submodules
cd yambox-fast-rua
bash Start-RUA.sh --open
```

只查看样例需要 Python 3.10 以上及支持 DecompressionStream 的现代浏览器。默认页面为 [127.0.0.1:18749](http://127.0.0.1:18749/#real)。端口占用时可加 `--port 18750`。可用 `--packet examples/task/right-rl3/low_lift/04.rgbd` 切换到试抬画面。

![默认启动显示的三路彩色与深度画面](docs/standalone.png)

## 实验进度

任务要求右臂先将长条面包放入碗中并复位，再由左臂处理方形面包并复位。实验采用 **Fast-RUA-27B-RL 的 Q4_K_M 量化版**。模型选择手臂、物体位置和目标位置，本地程序依据标定、已有抓取经验和实测反馈规划与执行动作。

| 记录 | 实际观测 |
| --- | --- |
| 右臂前两次 | 两次都未通过接触确认，未带物转移 |
| 右臂第三次 | 试抬时面包升高约 17.6 mm，随后放入碗中。右臂回到起始姿态附近，收到 7 个电机的断使能确认 |
| 左臂 | 腕部图像未通过双侧抓取检查。回程时关节跟踪误差触发保护，缺少最终复位与断使能回执 |

**整条双臂指令未完成。** 此次记录包含人工调试和重试，不作为单次零样本成功率，也未验证 27B-Real 权重。详见[原始画面与记录索引](docs/EXPERIMENT.md)。

## 离线复核

复核环境为 Linux x86_64、Python 3.12。已克隆但缺少上游依赖时先执行 `git submodule update --init --recursive`。只运行基础测试可安装 `requirements.txt`，几何与浏览器检查另需研究依赖。

```bash
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements-research.txt
python -B -m unittest discover -v
python -B -m yambox02.observe --packet examples/bread/1797849542593587343/00.rgbd --require-depth
python -B -m yambox02.fast_rua --packet examples/bread/1797849542593587343/00.rgbd
python -B tools/replay.py
python -B tools/replay.py --geometry
```

- 单元测试核对标定文件、RGB-D 包、提议解析、历史模型输入和可用的设备回执。重建模型视图需要固定版本的 Fast-RUA 子模块，缺少时该项会跳过。
- `tools/replay.py` 在临时目录用模拟驱动复核两臂各 12 种反馈情形。加 `--geometry` 后检查碰撞、轨迹和三组动力学参数。可加 `--arm right` 或 `--arm left` 单独检查。
- 浏览器检查使用已安装的 Google Chrome，运行 `python -B -m yambox02.check_browser --packet examples/bread/1797849542593587343/00.rgbd`。它只向本机测试服务读取画面。
- [Fast-RUA 决策适配器](yambox02/decision.py) 仅访问本机模型服务。模型权重与推理服务需另行准备。[模型版本及文件校验值](examples/model.json) 可供比对。

## 接入相机与原操作台

在已配置 SSH 别名 `yambox02`、主机密钥和现场采集环境的工作站上，使用 `bash yambox02/start.sh` 启用只读相机。首次运行会获取并检查工位文件，原采集台占用相机时优先共享彩色预览。三机无硬件同步。双腕缺少与采集时刻同步的法兰位姿，不能据此直接推算基座坐标。

[原操作台补丁与还原方法](integration/README.md) 保留在 Agent-RUA 中接入真机页时的五处文件变更。独立入口不依赖原项目的仿真和榜单数据。

## 目录与数据范围

| 目录 | 内容 |
| --- | --- |
| [yambox02](yambox02) | 工位校验、SSH 只读采集、帧解析、Fast-RUA 观测与决策 |
| [yambox02/research](yambox02/research) | 从原本机实验目录提取的 68 个研究模块，含几何、控制、接触判别与诊断 |
| [scripts/rua_board](scripts/rua_board) | 独立三路观测页面与本机服务 |
| [examples](examples) | 82 组 RGB-D 样例、模型提议、实验日志、离线标定与动力学模型 |
| [tools](tools) | 不依赖真机的模拟反馈与几何检查入口 |

工位序列号已在示例中替换为占位值。本机活动标定、SSH 配置、权重、下载分片、未筛选采集缓存和一次性真机执行文件均不入库。请保留仓库的私有设置。

[Fast-RUA](https://github.com/roboterax/Fast-RUA/tree/76cde4285fe89b47512dc12028fde914704b1dfa) 以原提交作为子模块。I2RT 模型附有 [MIT 许可](examples/station/i2rt-LICENSE)。操作台沿用 Agent-RUA 的样式与交互，保留 SkyRUA 的 [许可](third_party/skyrua/LICENSE)和[声明](third_party/skyrua/NOTICE)。
