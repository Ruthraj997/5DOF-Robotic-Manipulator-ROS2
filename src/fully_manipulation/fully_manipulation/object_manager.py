"""Configurable object target management with clean interface for future OpenCV/ROS 2 vision."""

from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import List, Optional, Sequence


@dataclass
class ObjectTarget:
    """Represents a manipulable object's identity, dimensions, and world pose."""

    object_id: str
    position: List[float]
    size: List[float]
    grasp_yaw: float = 0.0
    classification: str = 'cube'


class ObjectDetectorInterface(ABC):
    """Abstract detector interface so vision-based detection can replace static coordinates."""

    @abstractmethod
    def detect_object(self, object_id: str) -> Optional[ObjectTarget]:
        """Return detected object pose in world frame, or None if not found."""


class StaticConfigDetector(ObjectDetectorInterface):
    """Provides configured object pose until camera perception is attached."""

    def __init__(self, target: ObjectTarget) -> None:
        self._target = target

    def update_position(self, position: Sequence[float]) -> None:
        self._target.position = [float(position[0]), float(position[1]), float(position[2])]

    def detect_object(self, object_id: str) -> Optional[ObjectTarget]:
        if object_id == self._target.object_id:
            return ObjectTarget(
                object_id=self._target.object_id,
                position=list(self._target.position),
                size=list(self._target.size),
                grasp_yaw=self._target.grasp_yaw,
                classification=self._target.classification,
            )
        return None


class CameraVisionDetector(ObjectDetectorInterface):
    """Future OpenCV + ROS 2 camera detector stub (pixel -> camera frame -> world via tf2).

    When a camera topic (e.g. /camera/image_raw + /camera/camera_info) is connected,
    this class will:
      1. Run OpenCV segmentation/detection to locate pixel (u, v) and classification.
      2. Deproject (u, v, depth) into the camera optical frame.
      3. Transform camera frame -> world frame via tf2_ros.Buffer.
      4. Return an ObjectTarget with the estimated world pose.
    """

    def __init__(self, camera_frame: str = 'camera_color_optical_frame') -> None:
        self.camera_frame = camera_frame

    def detect_object(self, object_id: str) -> Optional[ObjectTarget]:
        raise NotImplementedError(
            'CameraVisionDetector is a placeholder for Phase 10 camera integration; '
            'use StaticConfigDetector until a camera stream is attached.'
        )


class ObjectManager:
    """Tracks pick and placement targets cleanly decoupled from perception."""

    def __init__(
        self,
        object_id: str,
        pick_position: Sequence[float],
        place_position: Sequence[float],
        cube_size: Sequence[float],
        detector: Optional[ObjectDetectorInterface] = None,
    ) -> None:
        self.object_id = object_id
        self.cube_size = [float(v) for v in cube_size]
        self._static_detector = StaticConfigDetector(
            ObjectTarget(
                object_id=object_id,
                position=[float(v) for v in pick_position],
                size=list(self.cube_size),
            )
        )
        self._detector: ObjectDetectorInterface = detector or self._static_detector
        self.place_position: List[float] = [float(v) for v in place_position]

    def set_pick_position(self, position: Sequence[float]) -> None:
        self._static_detector.update_position(position)

    def set_place_position(self, position: Sequence[float]) -> None:
        self.place_position = [float(v) for v in position]

    def get_pick_target(self) -> Optional[ObjectTarget]:
        return self._detector.detect_object(self.object_id)

    def mark_placed_at(self, new_position: Sequence[float]) -> None:
        """Update tracked object pose after placement for repeatable multi-cycle operation."""
        self._static_detector.update_position(new_position)
