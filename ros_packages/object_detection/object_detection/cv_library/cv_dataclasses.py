from __future__ import annotations

import sys
from dataclasses import dataclass
from typing import TypeAlias

import numpy as np
from numpy.typing import NDArray

from autoboat_msgs.msg import ObjectDetectionResult, ObjectDetectionResultsList

LocalizationResultsMap: TypeAlias = dict[int, tuple[int, str, NDArray[np.float64]]] # {oid: (cid, class_name, pos)}

@dataclass(slots=True, eq=False)
class LocalizationNodeParameters:
    """Parameters for the localization node. All values here are overridden by the default parameters."""

    stereo_weight: float = 0.5 # Weight between stereo and triangulation results. 0.5 = even weight.
                               # < 0.5 means triangulation is more important

@dataclass(slots=True, eq=False)
class TriangulationParameters:
    """Parameters for the triangulation engine. All values here are overridden by the default parameters."""

    max_tracks: int = 300
    min_baseline: float = np.radians(5) # The boat must have moved at least 5 degrees to be able to triangulate

@dataclass(slots=True, eq=False)
class StereoParameters:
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
class LocalizationFilterParameters:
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

    c_x: float
    c_y: float
    width: float
    height: float
    object_id: int
    class_id: int
    class_name: str

    @classmethod
    def from_ros(cls, obj: ObjectDetectionResult) -> BBox:
        """Return an instance of BBox from the given ros message."""
        return cls(
            c_x = float(obj.x_position),
            c_y = float(obj.y_position),
            width = float(obj.width),
            height = float(obj.height),
            object_id = int(obj.object_id),
            class_id = int(obj.class_id),
            class_name = sys.intern(obj.obj_label)
        )

@dataclass(frozen=True, slots=True, kw_only=True, eq=False)
class StereoDetections:
    left_bboxes: list[BBox]
    right_bboxes: list[BBox]

    @classmethod
    def from_ros(cls, msg: ObjectDetectionResultsList) -> StereoDetections:
        """Return an instance of StereoDetections from the given ros message."""
        pass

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
