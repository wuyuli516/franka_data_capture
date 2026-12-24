# Franka Data Capture, Inference, and Evaluation

<p>
  <a href="./README.md"><img src="./docs/assets/readme-language/zh-link.png" width="182" height="54"
       alt="Simplified Chinese"></a><img src="./docs/assets/readme-language/en-current.png"
       width="102" height="54" alt="English (current language)">
</p>

Collect demonstrations, run π0.5 policies, and record evaluation outcomes on a Franka FR3. During **joint-space leader–follower teleoperation**, the operator moves the leader arm and the Franka follower tracks its joint and gripper commands. The browser interface records synchronized RGB-D images, joint feedback, and actions, then exports saved episodes to **LeRobot v3**.

## Choose a Workflow

| Feature | What you can do | Guide |
| --- | --- | --- |
| Demonstration capture | Record dual-camera demonstrations through leader–follower teleoperation and export batches to LeRobot v3 | [Deployment and capture (Chinese)](./docs/deployment.md) |
| Scene alignment | Select one of four tasks and compare the first demonstration frames with live views from the fixed and wrist cameras | [Scene alignment (Chinese)](./docs/scene_alignment.md) |
| Real-robot inference | Preview predicted actions, execute the policy from Initial Pose, and record success and failure by task | [Real-robot inference (Chinese)](./docs/policy_ui.md) |
| Robustness evaluation | Use the same interface and workflow with a dedicated directory for evaluation progress and results | [Robustness evaluation (Chinese)](./docs/robustness_policy_ui.md) |

## Try Simulated Capture

On Linux with Git, uv, and Python 3.12 installed, run the following commands.

```bash
git clone https://github.com/wuyuli516/franka_data_capture.git
cd franka_data_capture
./scripts/install-capture.sh
./scripts/start-capture.sh --simulate --dual-camera
```

Open <http://127.0.0.1:8079> and select **English**. Enter a task prompt, set the episode target to **1**, and record and save a simulated demonstration. When conversion finishes, download the ZIP under **Exported Datasets**. Simulation uses synthetic images and joint data.

## Record a Batch

1. **Prepare.** Check the camera feeds and live leader–follower alignment. Before a new batch, enter a task prompt and set an episode target. To update the start pose, use **Set Initial Pose** and **Confirm Initial Pose**.
2. **Record.** Click **Start Recording**, perform one demonstration, then choose **Save** or **Discard**. Saved episodes that pass validation enter the export queue. You can start the next episode as soon as the recorder is ready, even if conversion is still running.
3. **Finish.** The dataset is packaged automatically when the target is reached. To finish early, click **End Batch Early**. Download the ZIP and open its `dataset/` directory with LeRobot v3.

The interface shows how many episodes are saved, remaining, converted, and queued. To export previously saved episodes, select episodes with the same task and compatible camera settings, then click **Convert Selected Episodes to LeRobot**. Manual and automatic exports share the same queue.

## Run and Evaluate a Policy

1. Set the camera serial numbers, robot address, and Initial Pose path in `.run/policy-ui/site.json`, then start the π0.5 model service. [Local configuration (Chinese)](./docs/policy_ui.md) · [Model service and offline replay](./docs/policy_replay.md)
2. Use the scene alignment page to match the demonstration setup, then preview an action chunk with the one-shot prediction control. Before starting real-robot inference, confirm the robot is at its Initial Pose and check the save location. The model predicts 25 steps per request. By default, the controller executes the first 10, then takes a fresh dual-camera RGB observation and reads the measured state again. [Real-robot workflow (Chinese)](./docs/policy_ui.md)
3. Set a trial target for each task and label each attempt as a success, a failure, or skipped. Successes and failures count toward the target. Skipped attempts keep their recordings. Release control in the current window before switching between inference windows. [Robustness workflow (Chinese)](./docs/robustness_policy_ui.md)

| Mode | Results directory |
| --- | --- |
| Standard real-robot inference | `.run/policy-ui/trials/` |
| Robustness evaluation | `.run/policy-ui/robustness_trials/` |

Each attempt saves two MP4 videos, frame timestamps (`frames.jsonl`), model predictions and execution logs (`events.jsonl`), and the run configuration and stop reason (`run.json`). Labeling an attempt writes its outcome to `result.json`. [Inference record fields (Chinese)](./docs/policy_ui.md)

## Capture Dataset Format

| Field | Contents |
| --- | --- |
| `observation.images.left`, `observation.images.right` | RGB video from the left and right cameras |
| `observation.state` | 8 values: seven measured joint angles (rad) and measured gripper opening (m) |
| `action` | 8 values: seven target joint angles (rad) and target gripper opening (m) |
| Task instruction | The prompt entered during recording |
| Sidecar files | Native 16-bit depth PNGs, camera calibration, and frame alignment records |

Camera frames and actions are paired by timestamp. Raw frames and timestamps are stored separately. [Data fields and alignment rules (Chinese)](./docs/episodes.md)
