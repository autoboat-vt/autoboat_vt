import json
import os
import re
from copy import copy
from dataclasses import replace
from threading import Lock

import numpy as np
from cv2 import undistortPoints
from jsonc_parser.parser import JsoncParser
from pymap3d import enu2geodetic, geodetic2enu

import rclpy
from geometry_msgs.msg import Quaternion
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Bool, Float32, String

from autoboat_msgs.msg import LocalizationResults, LocalizedObject, StereoDetectionResults
from object_detection.config.camera_config import get_camera_config

from .cv_library.cv_dataclasses import (
    Frustum,
    LocalizationNodeParameters,
    LocalizationResultsMap,
    OriginPose,
    Pose,
    StereoDetections,
)
from .cv_library.localization_filter import LocalizationFilter
from .cv_library.stereo_depth import StereoMatcher
from .cv_library.triangulation import ObjectTriangulator

EARTH_RADIUS = 6378137.0 # Radius of Earth in meters

IS_DEV_CONTAINER = re.search("/home/ws", os.getcwd()) is not None
PATH_TO_PKG_DIR = "/home/ws/ros_packages" if IS_DEV_CONTAINER else f"{os.path.expanduser('~')}/autoboat_vt/ros_packages"

PATH_TO_PARAMETERS_FILE = f"{PATH_TO_PKG_DIR}/object_detection/object_detection/config/cv_default_parameters.jsonc"

class LocalizationNode(Node):
    def __init__(self) -> None:
        super().__init__('localization_node')
        self.params = LocalizationNodeParameters()
        self.cam_config = get_camera_config()

        self.triangulator = ObjectTriangulator(self.get_logger().info, self.cam_config)
        self.stereo_matcher = StereoMatcher(self.get_logger().info, self.cam_config)
        self.localization_filter = LocalizationFilter(self.get_logger().info, self.triangulator.delete_track)

        self._read_default_parameters()

        self.localization_results_publisher = self.create_publisher(
            msg_type=LocalizationResults, topic="/localization_results", qos_profile=10
        )
        self.emergency_stop_publisher = self.create_publisher(
            msg_type=Bool, topic="/object_detection_emergency_stop", qos_profile=10
        )

        self.create_subscription(msg_type=NavSatFix, topic="/position", callback=self._position_callback,
                                 qos_profile=qos_profile_sensor_data)
        self.create_subscription(msg_type=Float32, topic="/heading", callback=self._heading_callback,
                                 qos_profile=qos_profile_sensor_data)
        self.create_subscription(msg_type=Quaternion, topic="/compass_quaternion", callback=self._quat_callback,
                                 qos_profile=qos_profile_sensor_data)
        self.create_subscription(msg_type=StereoDetectionResults, topic="/stereo_detection_results",
                                 callback=self._object_detection_callback, qos_profile=10)
        self.create_subscription(msg_type=String, topic="/localization_parameters",
                                 callback=self._localization_parameters_callback, qos_profile=10)

        self.position_lock = Lock()
        self.current_position = Pose() # position of the left camera, not the gps sensor
        self.origin_position: OriginPose = None # Position of the left camera when we first get a gps reading.
                                                # Used to convert to ENU coordinates
        self.origin_position = OriginPose(latitude=0, longitude=0, altitude=0) # DEBUG ONLY. REMOVE LATER.
                                                                               # This is just so we can test without a gps sensor
        self.valid_heading = True # Remember to switch to false

    def _read_default_parameters(self) -> None:
        try:
            parameters = JsoncParser.parse_file(PATH_TO_PARAMETERS_FILE)
        except Exception as e:
            self.get_logger().error(f"Error reading parameters file: {e}")
            return
        self._update_parameters(parameters)

    def _heading_callback(self, msg: Float32) -> None:
        # Heading input is degrees counterclockwise from east. Convert to radians
        with self.position_lock:
            self.current_position.head = np.radians(msg.data)
            self.valid_heading = True

    def _position_callback(self, msg: NavSatFix) -> None:
        with self.position_lock:
            if self.origin_position is None:
                self.origin_position = OriginPose(
                    latitude=msg.latitude,
                    longitude=msg.longitude,
                    altitude=self.cam_config.altitude
                )
            if self.valid_heading:
                enu = geodetic2enu(msg.latitude, msg.longitude, self.cam_config.altitude, self.origin_position.latitude,
                                   self.origin_position.longitude, self.origin_position.altitude)
                forward = self.cam_config.gps_dist
                right = 0 - self.cam_config.baseline / 2 # using the left camera.

                d_x = np.cos(self.current_position.head) * forward + np.sin(self.current_position.head) * right
                d_y = np.sin(self.current_position.head) * forward - np.cos(self.current_position.head) * right
                self.current_position.x = enu[0] + d_y
                self.current_position.y = enu[1] + d_x
                self.current_position.z = self.cam_config.altitude # We could set it to enu[2]

    def _quat_callback(self, msg: Quaternion) -> None:
        pass
        # with self.position_lock:
        #     self.current_position.head = np.radians(msg.w * 180)
        #     self.current_position.head = 0

    def _localization_parameters_callback(self, msg: String) -> None:
        new_parameters_json = json.loads(msg.data)
        self._update_parameters(new_parameters_json)

    def _object_detection_callback(self, msg: StereoDetectionResults) -> None:
        if self.origin_position is None or not self.valid_heading:
            self.get_logger().warn(f"Position: {self.origin_position is None}\nHeading: {self.valid_heading}")
            return
        with self.position_lock:
            # Copy position data so it doesn't change mid-calculation
            curr_pos = copy(self.current_position)

        stereo_objs: StereoDetections = StereoDetections.from_ros(msg)
        rectified_objs = self._rectify_points(stereo_objs)
        stereo_results = self.stereo_matcher.process_stereo(rectified_objs.left_bboxes, rectified_objs.right_bboxes, curr_pos)
        triangulation_results = self.triangulator.triangulate(rectified_objs.left_bboxes, curr_pos)
        merged_results = self._merge_triangulation_and_stereo(triangulation_results, stereo_results)
        frustum = self._calc_frustum(curr_pos)
        filtered_results = self.localization_filter.filter_results(frustum, rectified_objs.frame_num, merged_results)
        self._publish_results(filtered_results)

    def _rectify_points(self, stereo_objs: StereoDetections) -> StereoDetections:
        rectified_pts_l = []
        rectified_pts_r = []
        pts_l = [[obj.cx, obj.cy] for obj in stereo_objs.left_bboxes]
        pts_r = [[obj.cx, obj.cy] for obj in stereo_objs.right_bboxes]
        if (len(pts_l) != 0):
            in_l = np.ascontiguousarray(pts_l, dtype=np.float64).reshape(-1, 1, 2)
            rect_l = undistortPoints(in_l, self.cam_config.intrinsics.K_L, self.cam_config.intrinsics.D_L,
                                            R=self.cam_config.intrinsics.R_L, P=self.cam_config.intrinsics.P_L)
            rectified_pts_l = rect_l.reshape(-1, 2).tolist()
        if (len(pts_r) != 0):
            in_r = np.ascontiguousarray(pts_r, dtype=np.float64).reshape(-1, 1, 2)
            rect_r = undistortPoints(in_r, self.cam_config.intrinsics.K_R, self.cam_config.intrinsics.D_R,
                                            R=self.cam_config.intrinsics.R_R, P=self.cam_config.intrinsics.P_R)
            rectified_pts_r = rect_r.reshape(-1, 2).tolist()

        return replace(stereo_objs,
            left_bboxes = [replace(stereo_objs.left_bboxes[i], cx=rectified_pts_l[i][0], cy=rectified_pts_l[i][1])
                           for i in range(len(rectified_pts_l))],
            right_bboxes = [replace(stereo_objs.right_bboxes[i], cx=rectified_pts_r[i][0], cy=rectified_pts_r[i][1])
                            for i in range(len(rectified_pts_r))]
        )

    def _merge_triangulation_and_stereo(self, triangulation_results: LocalizationResultsMap,
                                        stereo_results: LocalizationResultsMap) -> LocalizationResultsMap:
        # Merge triangulation into stereo. Take weighted average
        for oid, (cid, class_name, pos) in triangulation_results.items():
            if oid in stereo_results:
                new_pos = stereo_results[oid][2] * self.params.stereo_weight + pos * (1 - self.params.stereo_weight)
                stereo_results[oid] = (cid, class_name, new_pos)
            else:
                stereo_results[oid] = (cid, class_name, pos)
        return stereo_results

    def _calc_frustum(self, curr_pos: Pose) -> Frustum:
        # For now assume camera is level
        # Maybe move this calculation to localization_filter?
        forward = np.array([ # normalized forward vector of the camera
            np.cos(curr_pos.head),
            np.sin(curr_pos.head),
            0])
        right = np.array([ # normalized right vector of the camera
            np.cos(curr_pos.head - np.pi / 2),
            np.sin(curr_pos.head - np.pi / 2),
            0])
        up = np.array([0, 0, 1]) # normalized up vector of the camera
        position = np.array([curr_pos.x, curr_pos.y, curr_pos.z])
        near_clip = 0.5 # distance to close end of frustum
        far_clip = 50 # distance to far end of frustum. would need real testing
        vfov = 2 * np.arctan(self.cam_config.height / 2 / self.cam_config.intrinsics.fx)
        height_near = 2 * near_clip * np.tan(vfov / 2)
        width_near = height_near * self.cam_config.frame_width / self.cam_config.height
        height_far = 2 * far_clip * np.tan(vfov / 2)
        width_far = height_far * self.cam_config.frame_width / self.cam_config.height

        # Center points of the near and far faces
        center_near = position + forward * near_clip
        center_far = position + forward * far_clip

        # top/bottom, left/right, near/far
        tln = center_near + up * height_near / 2 - right * width_near / 2
        trn = center_near + up * height_near / 2 + right * width_near / 2
        bln = center_near - up * height_near / 2 - right * width_near / 2
        brn = center_near - up * height_near / 2 + right * width_near / 2
        tlf = center_far + up * height_far / 2 - right * width_far / 2
        trf = center_far + up * height_far / 2 + right * width_far / 2
        blf = center_far - up * height_far / 2 - right * width_far / 2
        brf = center_far - up * height_far / 2 + right * width_far / 2

        # Make the six faces
        # near, left, bottom, right, top, far
        # Should always point inside because of the calculation order
        left = np.cross(bln - tln, tlf - tln)
        left /= np.linalg.norm(left)
        far = np.cross(blf - tlf, trf - tlf)
        far /= np.linalg.norm(far)
        right = np.cross(brf - trf, trn - trf)
        right /= np.linalg.norm(right)
        near = np.cross(trn - tln, bln - tln)
        near /= np.linalg.norm(near)
        bottom = np.cross(brn - bln, blf - bln)
        bottom /= np.linalg.norm(bottom)
        top = np.cross(tlf - tln, trn - tln)
        top /= np.linalg.norm(top)

        # To calculate if a point is inside the frustum,
        # We need the vector and a point on the frustum.
        # We can just return two points on opposite corners.
        # like bln and trf
        return Frustum(
            left = left,
            right = right,
            near = near,
            far = far,
            bottom = bottom,
            top = top,
            bln = bln,
            trf = trf
        )

    def _update_parameters(self, new_params: dict[str, int]) -> None:
        # Maybe implement a param lock so they don't change mid-calculation
        self.params.update(new_params)
        self.triangulator.update_parameters(new_params)
        self.stereo_matcher.update_parameters(new_params)
        self.localization_filter.update_parameters(new_params)

    def _publish_results(self, results: LocalizationResultsMap) -> None:
        msg = LocalizationResults()
        msg.localization_results = []
        for oid, (cid, class_name, pos) in results.items():
            localized_object = LocalizedObject()
            localized_object.oid = oid
            localized_object.cid = cid
            localized_object.class_name = class_name
            obj_pos = enu2geodetic(pos[0], pos[1], pos[2], self.origin_position.latitude,
                                   self.origin_position.longitude, self.origin_position.altitude)
            localized_object.latitude = obj_pos[0]
            localized_object.longitude = obj_pos[1]
            msg.localization_results.append(localized_object)
        self.localization_results_publisher.publish(msg)

    def _publish_emergency_stop(self) -> None:
        msg = Bool()
        msg.data = True
        self.emergency_stop_publisher.publish(msg)

def main() -> None:
    rclpy.init()
    localization_node = LocalizationNode()
    try:
        rclpy.spin(localization_node)
    finally:
        localization_node.destroy_node()
        rclpy.shutdown()
