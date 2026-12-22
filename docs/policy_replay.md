# Franka policy replay

Use a recorded sample exported with RLinf's `toolkits.lerobot.export_franka_replay_sample`. The sample contains two 640×480 RGB arrays, seven measured joint angles in radians, the measured gripper opening in metres and the training prompt. It also contains the corresponding demonstration commands. Keep these files in `.run/inference-replay/`.

Run the RLinf `toolkits.realworld_inference.serve_franka_joint_pi05` module on the GPU host. Pass the SFT YAML, the complete checkpoint folder and its matching `norm_stats.json`. Forward the server's loopback port to a dedicated loopback port on the controller. With the forward established, run the following from the controller's capture checkout.

```bash
PYTHONPATH="$PWD/src" .venv/bin/python -m franka_capture.inference.replay \
  --fixture .run/inference-replay/eggplant.npz \
  --port 17052 --output .run/inference-replay/report.json
```

The client sends the two images, state and prompt. It retains the demonstration locally for comparison. The server returns absolute joint and gripper targets in radians and metres.
For action comparisons, the demonstration window must match the server horizon
(10 steps for the original model or 25 for the cropped model). The exporter
currently creates 10-step windows, which can also be used with the cropped
model in verification mode. The replay code operates on the recorded file and makes HTTP requests to the local forward.

Before sending prepared images, pnp reads the crop and input size from
the server. It crops the fixed camera only, then resizes and pads both
views to 224×224. A prepared request skips the server's image crop and resize.
State normalization, tokenization and action conversion still run on the server.

Start both ends with `--verify-only` for a CPU-only comparison of the model-ready
RGB bytes and the request latency. The timing report compares raw-resolution
and prepared images with the same lossless compression over one connection.
End-to-end timing includes pnp image preprocessing, packing and the request and
reply. The verification mode measures the preprocessing and transport path
without running the model. Live sensor acquisition and command execution are
outside this benchmark.
