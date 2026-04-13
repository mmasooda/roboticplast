"""Perception — RGB-D scene understanding.

Track A stack (simple, non-ROS-native for dev):
  - OpenCV color/shape heuristics for the three dev objects
    (water bottle, coffee cup, credit card via ArUco).
  - Back-project pixels to base_link via camera intrinsics + hand-eye extrinsic.

Track B stack (Isaac ROS path, later):
  - Isaac ROS image_pipeline (VPI rectify)
  - YOLOv8-seg + OWLv2 (TensorRT via NITROS)
  - nvblox TSDF → MoveIt planning scene
"""

from .detector import DetectedObject, ObjectDetector, SimpleCocoDetector
from .pose_estimation import PoseEstimator

__all__ = ["DetectedObject", "ObjectDetector", "PoseEstimator", "SimpleCocoDetector"]
