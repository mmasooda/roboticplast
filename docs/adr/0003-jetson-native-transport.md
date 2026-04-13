# ADR-0003: Jetson-native perception transport — Isaac ROS + NITROS

- **Status:** accepted
- **Date:** 2026-04-12
- **Deciders:** E2, E3, Judge
- **Context tags:** `perception`, `platform`, `performance`

## Context

The Jetson Orin Nano 8 GB has a 6-core A78AE CPU and 1024-core Ampere GPU (32 Tensor Cores), **no DLA, no PVA** (these exist only on Orin NX and AGX Orin respectively). Our prior plan called for plain `realsense2_camera` publishing `sensor_msgs/Image`, feeding a TensorRT detector, then hand-rolled point-cloud → downsample → planning scene. That plan round-trips every frame through CPU-side serialization and costs latency we do not have on this SKU.

NVIDIA provides Isaac ROS, a set of ROS 2 packages that use NITROS (NVIDIA Isaac Transport for ROS) — a type-adapted message system backed by NvSciBuf zero-copy. Frames stay on GPU memory across the whole graph. Relevant packages for our use case:

- `isaac_ros_image_pipeline` — GPU rectify, resize, format convert.
- `isaac_ros_dnn_image_encoder` — GPU-resident tensor input to TRT nodes.
- `isaac_ros_nvblox` — GPU TSDF volumetric mapping → publishes as `moveit_msgs/PlanningScene` or its own mesh format.
- `isaac_ros_visual_slam` — optional, for future mobile base work.

## Options

1. Plain ROS 2 messages + hand-rolled pipeline. Portable but CPU-bound on Orin Nano.
2. Isaac ROS end-to-end (NITROS transport, nvblox, DNN pipeline). Jetson-native, lower latency, lower CPU.
3. Hybrid: plain ROS for camera driver, Isaac ROS for detector and nvblox. Compromise; adds copy points.

## Decision

Option 2. Use Isaac ROS + NITROS as the perception backbone. Specifically:

- `realsense2_camera` publishes raw frames in a topic adapter that Isaac ROS consumes; if we hit copy-cost, switch to `isaac_ros_argus_camera` bridge or a custom NITROS publisher node.
- `isaac_ros_image_pipeline` for rectify + resize.
- `isaac_ros_dnn_image_encoder` → TensorRT-served detector (YOLOv8-seg + OWLv2).
- `isaac_ros_nvblox` fed from aligned-depth and pose (from TF); publishes TSDF and planning-scene updates.
- MoveIt 2 collision world is fed directly from nvblox.

## Consequences

- Positive:
  - Zero-copy GPU path.
  - Planning scene stays fresh at camera rate (not CPU-throttled).
  - NVENC can be used to record demo rosbags without CPU load.
- Negative:
  - Isaac ROS versioning tied to JetPack minor version; update cadence is less flexible.
  - Harder to run the same graph on x86 dev machines for testing — mitigate with an ONNX/CPU fallback for unit tests.
- Follow-up:
  - Pin Isaac ROS release tag matching JetPack 6.2 / L4T R36.5.
  - Write `docker/perception.Dockerfile` from the `isaac_ros_dev` base.
  - Benchmark end-to-end detection latency on D435i 640×480 color + aligned depth.
