# 真机推理——鲁棒性评测

评测入口在 `src/franka_capture/robustness_inference/`。8083 复用 8082 的四任务选择、双相机、模型与动作执行逻辑。每个任务的目标次数、成功失败记录和录像保存在 `.run/policy-ui/robustness_trials/`。普通推理记录保存在 `.run/policy-ui/trials/`。

## 在 8083 打开独立评测页面

先填写[本地推理配置](policy_ui.md#在控制端配置相机和机械臂)，再在仓库根目录运行以下命令打开只读预览。

```bash
bash scripts/start-robustness-inference.sh
```

需要真机执行时，在有交互终端的 控制端 会话中运行以下命令，并按提示验证 sudo。脚本会切换由它启动的 8083 预览。浏览器使用 `http://127.0.0.1:8083`。

```bash
bash scripts/start-robustness-inference.sh --enable-motion
```

## 切换控制权并保存评测结果

两个窗口共用同一台机械臂。先在 8082 结束执行、释放控制并暂停相机预览，再在 8083 选择任务、确认保存位置并到 Initial Pose。8083 的动作块、录像格式和结果标记方式沿用 [普通真机推理](policy_ui.md)。
