from collections.abc import Callable

import numpy as np
from numpy.typing import NDArray
from scipy.optimize import linear_sum_assignment

from object_detection.config.camera_config import CameraConfig

from .cv_dataclasses import BBox, LocalizationResultsMap, Pose, StereoParameters

DUMMY_COST = 1e12 # dummy cost so it doesn't error for linear_sum_assignment when a row or column is all infinite

class StereoMatcher:
    def __init__(self, info_callback: Callable[[str], None], cam_config: CameraConfig) -> None:
        self.info_callback = info_callback
        self.params = StereoParameters()
        self.cam_config = cam_config

    def process_stereo(self, objs_left: list[BBox], objs_right: list[BBox],
                       curr_pos: Pose) -> LocalizationResultsMap:
        """Calculate positions of objects using stereo depth."""
        self.info_callback("Received new objects")
        cost_matrix, row_ind, col_ind = self._match_points(objs_left, objs_right)

        results: LocalizationResultsMap = {}
        for i in range(len(row_ind)):
            row = row_ind[i]
            col = col_ind[i]
            if (cost_matrix[row][col] < DUMMY_COST):
                left_obj = objs_left[row]
                right_obj = objs_right[col]
                pos = self._calc_pos(left_obj, right_obj, curr_pos)
                results[left_obj.object_id] = (left_obj.class_id, left_obj.class_name, pos)
                self.info_callback(f"Paired object {left_obj.object_id} to {right_obj.object_id}. "
                                   f"Distance: "
                                   f"{np.linalg.norm(pos - np.array([curr_pos.x, curr_pos.y, curr_pos.z])):.2f} meters")
        return results

    def _get_cost(self, left: BBox, right: BBox) -> float:
        if (left.class_id != right.class_id):
            return DUMMY_COST
        
        x_diff = left.c_x - right.c_x

        if (x_diff < 0 - self.params.buffer_x):
            return DUMMY_COST
        
        x_diff = abs(x_diff)
        
        y_diff = abs(left.c_y - right.c_y)
        if (y_diff > self.params.buffer_y):
            return DUMMY_COST
        
        h_diff = abs(left.height - right.height)
        
        return (self.params.w_x * x_diff) + (self.params.w_y * y_diff) + (self.params.w_h * h_diff)

    def _match_points(self, left: list[BBox], right: list[BBox]) -> tuple[NDArray[np.float64], list[int], list[int]]:
        cost_matrix = np.empty((len(left), len(right)))
        # Cost matrix
        # Left points make rows
        # Right points make columns
        for i in range(len(left)):
            for j in range(len(right)):
                cost_matrix[i][j] = self._get_cost(left[i], right[j])
        row_ind, col_ind = linear_sum_assignment(cost_matrix)
        return (cost_matrix, row_ind, col_ind)
    
    def _calc_pos(self, left_obj: BBox, right_obj: BBox, curr_pos: Pose) -> NDArray[np.float64]:
        depth = (self.cam_config.intrinsics.fx * self.cam_config.baseline) / (left_obj.c_x - right_obj.c_x)
        right = (left_obj.c_x - self.cam_config.intrinsics.cx) * depth / self.cam_config.intrinsics.fx
        d_x = depth * np.cos(curr_pos.head) + right * np.sin(curr_pos.head)
        d_y = depth * np.sin(curr_pos.head) - right * np.cos(curr_pos.head)
        # maybe we need to calculate elevation? over 1 km the z-coordinate drops 0.1 meters
        return np.array([d_x + curr_pos.x, d_y + curr_pos.y, 0.2])

    def update_parameters(self, new_params: dict[str, int | float]) -> None:
        """Update parameters."""
        self.params.w_x = new_params.get("w_x", self.params.w_x)
        self.params.w_y = new_params.get("w_y", self.params.w_y)
        self.params.w_h = new_params.get("w_h", self.params.w_h)
        self.params.buffer_x = new_params.get("buffer_x", self.params.buffer_x)
        self.params.buffer_y = new_params.get("buffer_y", self.params.buffer_y)
