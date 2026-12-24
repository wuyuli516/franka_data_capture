# Franka 数据采集、真机推理与评测

<p>
  <img src="./docs/assets/readme-language/zh-current.png" width="108" height="54"
       alt="简体中文（当前语言）"><a href="./README.en.md"><img
       src="./docs/assets/readme-language/en-link.png" width="102" height="54" alt="English"></a>
</p>

在 Franka FR3 上采集示范、运行 π0.5 策略并记录真机评测结果。用**关节空间主从遥操作**采集时，操作者移动主臂，Franka 从臂跟随关节和夹爪指令。网页同步记录 RGB-D 图像、关节反馈和动作，并将保存的回合导出为 **LeRobot v3**。

## 选择工作流程

| 功能 | 可以做什么 | 操作指南 |
| --- | --- | --- |
| 示范采集 | 用主从臂遥操作录制双相机示范，批量导出 LeRobot v3 | [部署与采集](./docs/deployment.md) |
| 场景对齐 | 选择四个任务之一，将示范开头的主相机和腕部相机画面与实时画面并排比对 | [场景对齐](./docs/scene_alignment.md) |
| 真机推理 | 预览模型动作，回到 Initial Pose 后执行策略，按任务记录成功和失败 | [真机推理](./docs/policy_ui.md) |
| 鲁棒性评测 | 复用真机推理界面和操作流程，在独立目录保存评测进度与结果 | [鲁棒性评测](./docs/robustness_policy_ui.md) |

## 体验模拟采集

在装有 Git、uv 和 Python 3.12 的 Linux 机器上运行：

```bash
git clone https://github.com/wuyuli516/franka_data_capture.git
cd franka_data_capture
./scripts/install-capture.sh
./scripts/start-capture.sh --simulate --dual-camera
```

打开 <http://127.0.0.1:8079>，可在右上角切换界面语言。填一条任务指令，目标条数设为 **1**，录制并保存一条模拟示范。转换完成后，从「已转换数据集」下载 ZIP。模拟模式使用合成图像和关节数据。

## 连续录制

1. **准备录制。** 查看相机画面和主从臂实时对齐。开始新的一批前，填写非空 Prompt 和目标条数。需要更换起始位时，使用「开始设置 Initial Pose」和「确定 Initial Pose」。
2. **录制回合。** 点「开始录制」执行一次示范，然后选「保存」或「丢弃」。保存通过校验后自动排队转换。满足下一条的开录条件后，可以边转换边录制。
3. **完成本批。** 到达目标条数后自动打包，也可以点击「提前结束本批」。下载 ZIP 后，解压其中的 `dataset/` 即可用 LeRobot v3 读取。

页面显示已保存、还差几条、已转换和排队数量。需要单独导出已保存的回合时，选择同一任务且相机配置兼容的回合，点「转换所选回合为 LeRobot」。手动导出与批内自动转换共用队列。

## 真机推理与评测

1. 在 `.run/policy-ui/site.json` 填写相机序列号、机械臂地址和 Initial Pose 路径，然后启动 π0.5 模型服务。 [本地配置](./docs/policy_ui.md#在控制端配置相机和机械臂) · [模型服务与离线回放](./docs/policy_replay.md)
2. 用场景对齐界面对照训练示范摆放道具，再用「预测一次」预览动作。开始真机推理前，确认机器人已到 Initial Pose，并检查本轮保存位置。模型每次预测 25 步，默认执行前 10 步，再重新读取双路 RGB 和实测状态。 [真机推理操作](./docs/policy_ui.md)
3. 设置每个任务的目标次数，逐条标记成功、失败或跳过。进度按成功和失败计数，跳过的录像也会留档。切换推理窗口前，先释放当前窗口的控制。 [鲁棒性评测操作](./docs/robustness_policy_ui.md)

| 模式 | 结果目录 |
| --- | --- |
| 普通真机推理 | `.run/policy-ui/trials/` |
| 鲁棒性评测 | `.run/policy-ui/robustness_trials/` |

每次尝试独立保存双路 MP4、视频帧时间戳（`frames.jsonl`）、模型预测和执行记录（`events.jsonl`），以及运行配置和结束原因（`run.json`）。人工标记写入 `result.json`。 [推理记录字段](./docs/policy_ui.md#每轮自动保存双路视频状态和动作)

## 采集数据格式

| 字段 | 内容 |
| --- | --- |
| `observation.images.left`、`observation.images.right` | 左、右相机 RGB 视频 |
| `observation.state` | 8 维，7 个实测关节角（rad）和实测夹爪开口（m） |
| `action` | 8 维，7 个目标关节角（rad）和目标夹爪开口（m） |
| 任务指令 | 录制时填写的 Prompt |
| 配套文件 | 原生 16 位深度 PNG、相机标定与帧对齐记录 |

双相机和动作按时间戳配对，原始帧和时间戳独立保存。 [数据字段和对齐规则](./docs/episodes.md)
