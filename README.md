# Franka 数据采集

<p>
  <img src="./docs/assets/readme-language/zh-current.png" width="108" height="54"
       alt="简体中文（当前语言）"><a href="./README.en.md"><img
       src="./docs/assets/readme-language/en-link.png" width="102" height="54" alt="English"></a>
</p>

用**关节空间主从遥操作**采集 Franka FR3 的示范数据。操作者用手移动主臂，Franka 从臂跟随主臂给出的关节和夹爪指令。网页同步采集 RGB-D 图像、关节反馈和动作，并将保存的回合导出为 **LeRobot v3**。

## 快速体验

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

## 数据格式

| 字段 | 内容 |
| --- | --- |
| `observation.images.left`、`observation.images.right` | 左、右相机 RGB 视频 |
| `observation.state` | 8 维，7 个实测关节角（rad）和实测夹爪开口（m） |
| `action` | 8 维，7 个目标关节角（rad）和目标夹爪开口（m） |
| 任务指令 | 录制时填写的 Prompt |
| 配套文件 | 原生 16 位深度 PNG、相机标定与帧对齐记录 |

双相机和动作按时间戳配对，原始帧和时间戳独立保存。 [数据字段和对齐规则](https://github.com/wuyuli516/franka_data_capture/blob/main/docs/episodes.md#机器人字段)
