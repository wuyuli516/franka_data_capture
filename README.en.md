# Franka Data Capture

<p>
  <a href="./README.md"><img src="./docs/assets/readme-language/zh-link.png" width="182" height="54"
       alt="Simplified Chinese"></a><img src="./docs/assets/readme-language/en-current.png"
       width="102" height="54" alt="English (current language)">
</p>

Collect Franka FR3 demonstrations using **joint-space leader–follower teleoperation**. The operator moves a leader arm by hand, and the Franka follower tracks its joint and gripper commands. The browser interface records synchronized RGB-D images, joint feedback, and actions, then exports saved episodes to **LeRobot v3**.

## Quick start

On Linux with Git, uv, and Python 3.12 installed, run the following commands.

```bash
git clone https://github.com/wuyuli516/franka_data_capture.git
cd franka_data_capture
./scripts/install-capture.sh
./scripts/start-capture.sh --simulate --dual-camera
```

Open <http://127.0.0.1:8079> and select **English**. Enter a task prompt, set the episode target to **1**, and record and save a simulated demonstration. When conversion finishes, download the ZIP under **Exported Datasets**. Simulation uses synthetic images and joint data.

## Record a batch

1. **Prepare.** Check the camera feeds and live leader–follower alignment. Before a new batch, enter a task prompt and set an episode target. To update the start pose, use **Set Initial Pose** and **Confirm Initial Pose**.
2. **Record.** Click **Start Recording**, perform one demonstration, then choose **Save** or **Discard**. Saved episodes that pass validation enter the export queue. You can start the next episode as soon as the recorder is ready, even if conversion is still running.
3. **Finish.** The dataset is packaged automatically when the target is reached. To finish early, click **End Batch Early**. Download the ZIP and open its `dataset/` directory with LeRobot v3.

The interface shows how many episodes are saved, remaining, converted, and queued. To export previously saved episodes, select episodes with the same task and compatible camera settings, then click **Convert Selected Episodes to LeRobot**. Manual and automatic exports share the same queue.

## Dataset format

| Field | Contents |
| --- | --- |
| `observation.images.left`, `observation.images.right` | RGB video from the left and right cameras |
| `observation.state` | 8 values: seven measured joint angles (rad) and measured gripper opening (m) |
| `action` | 8 values: seven target joint angles (rad) and target gripper opening (m) |
| Task instruction | The prompt entered during recording |
| Sidecar files | Native 16-bit depth PNGs, camera calibration, and frame alignment records |

Camera frames and actions are paired by timestamp. Raw frames and timestamps are stored separately. [Data fields and alignment rules (Chinese)](./docs/episodes.md)
