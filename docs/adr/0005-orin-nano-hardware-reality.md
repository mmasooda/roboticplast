# ADR-0005: Orin Nano 8 GB hardware reality — no DLA, no PVA, pure GPU path

- **Status:** accepted
- **Date:** 2026-04-12
- **Deciders:** E3, Judge
- **Context tags:** `platform`

## Context

Our initial plan implied use of the DLA (Deep Learning Accelerator) for inference offload and the PVA (Programmable Vision Accelerator) for custom CV kernels. Verification against the hardware:

| Accelerator | Jetson Orin Nano | Jetson Orin NX | Jetson AGX Orin |
|---|:---:|:---:|:---:|
| GPU (Ampere) | yes | yes | yes |
| DLA | **no** | 1× | 2× |
| PVA | **no** | **no** | 1× |
| NVENC / NVDEC | 1× / 1× | 1× / 1× | 1× / 2× |
| VIC | yes | yes | yes |
| OFA | yes | yes | yes |

The Jetson BSP still installs `nvidia-l4t-dla-compiler`, `nvidia-l4t-pva`, and `pva-sdk-2.5` packages; these install even on SKUs that lack the corresponding hardware. The services succeed at startup but have no target device.

## Decision

All accelerated inference and CV runs on GPU only. Specifically:

- Detection: TensorRT FP16 on GPU. Do not attempt `--useDLACore`.
- VPI: use CPU / CUDA / VIC / OFA backends. Do not request PVA backend.
- Documentation: remove all mentions of DLA/PVA from the architecture doc.
- Container bases: use `isaac_ros_dev` and `l4t-base` for r36.5. No DLA-specific variants.

## Consequences

- Positive:
  - Honest platform constraint documented up front. Nothing wasted on unavailable hardware.
  - Simpler deployment; one inference path.
- Negative:
  - All inference competes with perception for GPU time. Must benchmark and budget.
  - If a Track B field device upgrades to Orin NX, we revisit to add DLA offload for the detector.
- Follow-up:
  - `docs/architecture/orin_nano_resources.md` budget doc (GPU ms per node per frame).
  - Benchmark YOLOv8-seg at 640×480 on this SKU; target ≥15 FPS.
