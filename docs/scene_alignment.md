# 四任务道具摆放对齐

在独立网页里选择任务，左列显示该任务第一条示范的开头帧，右列显示当前画面。固定主相机用于对齐盘位，腕部相机用于核对盘内物体朝向。

将训练集解码出的 8 张原始 RGB PNG 和任务清单放到 `.run/scene-alignment/reference/`。该目录使用 `task0_fixed.png`、`task0_wrist.png` 到 `task3_fixed.png`、`task3_wrist.png` 命名。清单 `manifest.json` 是 JSON 数组，每项包含 LeRobot 的 `task_index`、`episode` 和完整 `prompt`。

从控制端的仓库根目录启动。主相机和腕部相机序列号读取[本地推理配置](policy_ui.md#在控制端配置相机和机械臂)。

```bash
PYTHONPATH="$PWD/src" .venv/bin/python -m franka_capture.inference.scene_alignment \
  --references .run/scene-alignment/reference --port 8081
```

在控制端浏览器打开 [对齐页面](http://127.0.0.1:8081)。页面只在本机监听，优先使用 8079 的双相机预览。8079 暂无预览且相机空闲时，上面的命令允许直接读取两路 RGB。单击「暂停实时画面」、切换到其他标签或关闭页面后，直接读取会在约 3 秒后释放相机。启动其他需要独占相机的程序前，可以先暂停对齐页面。
