from __future__ import annotations

import sys
from dataclasses import dataclass
from typing import TypeAlias

import numpy as np
from numpy.typing import NDArray

from autoboat_msgs.msg import ObjectDetectionResult

LocalizationResultsMap: TypeAlias = dict[int, str, tuple[int, NDArray[np.float64]]] # {oid: (cid, str, pos)}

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
            c_x = obj.x_position,
            c_y = obj.y_position,
            width = obj.width,
            height = obj.height,
            object_id = obj.object_id,
            class_id = obj.class_id,
            class_name = sys.intern(obj.obj_label)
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
