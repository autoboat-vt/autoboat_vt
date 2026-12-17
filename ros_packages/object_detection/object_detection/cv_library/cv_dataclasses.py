from __future__ import annotations

import sys
from dataclasses import dataclass, fields
from typing import Any, TypeAlias

import numpy as np
from numpy.typing import NDArray

from autoboat_msgs.msg import ObjectDetectionResult, StereoDetectionResults

LocalizationResultsMap: TypeAlias = dict[int, tuple[int, str, NDArray[np.float64]]] # {oid: (cid, class_name, pos)}

class ParameterList:
    def update(self, new_params: dict[str, Any]) -> None:
        """Update relevant fields if they exist in new_params."""
        for field in fields(self):
            if field.name in new_params:
                setattr(self, field.name, new_params[field.name])

@dataclass(slots=True, eq=False)
class LocalizationNodeParameters(ParameterList):
    """Parameters for the localization node. All values here are overridden by the default parameters."""

    stereo_weight: float = 0.5 # Weight between stereo and triangulation results. 0.5 = even weight.
                               # < 0.5 means triangulation is more important

@dataclass(slots=True, eq=False)
class TriangulationParameters(ParameterList):
    """Parameters for the triangulation engine. All values here are overridden by the default parameters."""

    max_tracks: int = 300
    min_baseline: float = np.radians(5) # The boat must have moved at least 5 degrees to be able to triangulate

@dataclass(slots=True, eq=False)
class StereoParameters(ParameterList):
    """Parameters for the stereo engine. All values here are overridden by the default parameters."""

    # Weights for x_diff, y_diff, and h_diff. Larger is more punishing
    w_x: int = 1
    w_y: int = 5
    w_h: int = 1

    buffer_x: int = 5 # How many pixels the right object can be right of the left object.
                      # When an object is very far away, the object will be approximately
                      # the same position in each frame. With the inconsistency from the inference,
                      # this could make the right object right of the left object.
    buffer_y: int = 20 # If the cameras are rectified, objects in the left and right should
                       # always fall along the same horizontal line. A buffer is good to
                       # account for inconsistency from inference.

@dataclass(slots=True, eq=False)
class LocalizationFilterParameters(ParameterList):
    """Parameters for the localization filter engine. All values here are overridden by the default parameters."""

    trust_threshold: int = 15 # When an object's trust is at least this, report its position
    trust_hit: int = 2 # Increase trust by this amount when we see it
    trust_miss: int = 1 # Lower trust by this amount when we should see it but don't
    max_trust: int = 60
    duplicate_threshold: int = 10 # If two objects are this distance in meters,
                                  # consider them the same physical objectt
    mu_ewa: float = 0.5 # Exponential weighted average weight. Lo mu means new results are valued more

@dataclass(frozen=True, slots=True, kw_only=True, eq=False)
class BBox:
    """A single bounding box detection."""

    cx: float # The x-coordinate of the center of the bounding box
    cy: float # The y-coordinate of the center of the bounding box
    width: float
    height: float
    object_id: int
    class_id: int
    class_name: str
    detector_confidence: float
    tracker_confidence: float

    @classmethod
    def from_ros(cls, obj: ObjectDetectionResult) -> BBox:
        """Return an instance of BBox from the given ros message."""
        return cls(
            cx = float(obj.x_position),
            cy = float(obj.y_position),
            width = float(obj.width),
            height = float(obj.height),
            object_id = int(obj.object_id),
            class_id = int(obj.class_id),
            class_name = sys.intern(obj.obj_label),
            detector_confidence = float(obj.detector_confidence),
            tracker_confidence = float(obj.tracker_confidence)
        )

    def to_ros(self) -> ObjectDetectionResult:
        """Return a ros message from the given instance of BBox."""
        return ObjectDetectionResult(
            x_position=self.cx,
            y_position=self.cy,
            width=self.width,
            height=self.height,
            object_id=self.object_id,
            class_id=self.class_id,
            obj_label=self.class_name,
            detector_confidence=self.detector_confidence,
            tracker_confidence=self.tracker_confidence
        )

@dataclass(frozen=True, slots=True, kw_only=True, eq=False)
class StereoDetections:
    """Represents the results of stereo object detection."""

    # Use the right frame for stereo only. Use the left as the primary and for triangulation
    left_bboxes: list[BBox]
    right_bboxes: list[BBox]
    ntp_timestamp: float
    model_name: str
    yolo_version: int
    threshold: float
    frame_num: int

    @classmethod
    def from_ros(cls, msg: StereoDetectionResults) -> StereoDetections:
        """Return an instance of StereoDetections from the given ros message."""
        left_bboxes = [BBox.from_ros(obj) for obj in msg.left_results]
        right_bboxes = [BBox.from_ros(obj) for obj in msg.right_results]
        ntp_timestamp = float(msg.ntp_timestamp)
        model_name = sys.intern(msg.model_name)
        yolo_version = int(msg.yolo_version)
        threshold = float(msg.threshold)
        frame_num = int(msg.frame_num)
        return cls(left_bboxes=left_bboxes,
                   right_bboxes=right_bboxes,
                   ntp_timestamp=ntp_timestamp,
                   model_name=model_name,
                   yolo_version=yolo_version,
                   threshold=threshold,
                   frame_num=frame_num
        )

    def to_ros(self) -> StereoDetectionResults:
        """Return a ros message from the given instance of StereoDetections."""
        return StereoDetectionResults(
            left_results=[obj.to_ros() for obj in self.left_bboxes],
            right_results=[obj.to_ros() for obj in self.right_bboxes],
            ntp_timestamp=self.ntp_timestamp,
            model_name=self.model_name,
            yolo_version=self.yolo_version,
            threshold=self.threshold,
            frame_num=self.frame_num
        )

@dataclass(frozen=True, slots=True, kw_only=True, eq=False)
class Frustum:
    """
    This represents the viewing frustum of the camera.

    The six faces of the frustum are represented by their normal unit vectors.
    They point inward.

    Two points (bottom left near, top right far) are included so that
    you can determine if a point lies inside the frustum.
    """

    left: NDArray[np.float64]
    right: NDArray[np.float64]
    near: NDArray[np.float64]
    far: NDArray[np.float64]
    bottom: NDArray[np.float64]
    top: NDArray[np.float64]
    bln: NDArray[np.float64] # bottom left near point
    trf: NDArray[np.float64] # top right far (opposite corner) point

@dataclass(slots=True, kw_only=True, eq=False)
class Pose:
    """Representation of the location and orientation of the left camera. Heading should be in radians."""

    x: float = 0
    y: float = 0
    z: float = 0
    head: float = 0 # Heading is radians counterclockwise of true east

@dataclass(frozen=True, slots=True, kw_only=True, eq=False)
class OriginPose:
    """Stores the starting latitude, longitude, and altitude of the boat."""

    latitude: float
    longitude: float
    altitude: float
