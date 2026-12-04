import json
import os
import re
from threading import Lock

import numpy as np
import yaml
from jsonc_parser.parser import JsoncParser
from pymap3d import enu2geodetic, geodetic2enu

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Bool, Float32, String

from autoboat_msgs.msg import LocalizationResults, LocalizedObject, ObjectDetectionResultsList

from .cv_library.cv_dataclasses import BBox, Frustum, LocalizationResultsMap, Pose
from .cv_library.localization_filter import LocalizationFilter
from .cv_library.stereo_depth import StereoMatcher
from .cv_library.triangulation import ObjectTriangulator

EARTH_RADIUS = 6378137.0 # Radius of Earth in meters

IS_DEV_CONTAINER = re.search("/home/ws", os.getcwd()) is not None
PATH_TO_PKG_DIR = "/home/ws/ros_packages" if IS_DEV_CONTAINER else f"{os.path.expanduser('~')}/autoboat_vt/ros_packages"

PATH_TO_PARAMETERS_FILE = f"{PATH_TO_PKG_DIR}/object_detection/object_detection/config/cv_default_parameters.jsonc"
CAMERA_CONFIG = f"{PATH_TO_PKG_DIR}/object_detection/object_detection/config/camera_config.yaml"

class LocalizationNode(Node):
    def __init__(self) -> None:
        super().__init__('localization_node')
        self.parameters = {
            "buffer_window_size": None, # The number of frames to keep in the buffer for triangulation.
                                        # Should be large enough to have multiple observations of the same object,
                                        # but small enough to not cause too much delay in publishing results.
            "iou_threshold": None, # If two detections are less than this distance apart, they are considered the same
                                   # object and the older one is deleted.
                                   # This is to prevent duplicate detections in triangulation.
            "update_rate": None, # How often to publish triangulation results in seconds. We only publish the most recent
                                 # detection for each object, so we don't need to publish every frame.
        }
        self._read_default_parameters()
        self.cam_list = self._read_camera_config()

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
        self.create_subscription(msg_type=ObjectDetectionResultsList, topic="/object_detection_results_list",
                                 callback=self._object_detection_callback, qos_profile=10)
        self.create_subscription(msg_type=String, topic="/localization_parameters",
                                 callback=self._localization_parameters_callback, qos_profile=10)

        self.position_lock = Lock()
        self.current_position = { # position of the left camera, not the gps sensor
            "x": 0,
            "y": 0,
            "z": 0,
            "head": 0 # default to true east. Heading is radians counterclockwise of true east
        }
        self.origin_position = {
            "latitude": 0,
            "longitude": 0,
            "altitude": 0
        }
        self.valid_origin_position = True
        self.valid_heading = True

        self.triangulator = ObjectTriangulator(self.get_logger().info, self.cam_list)
        self.stereo_matcher = StereoMatcher(self.get_logger().info, self.cam_list)
        self.stereo_weight = 0.5 # Weight between stereo and triangulation results. 0.5 = even weight.
                                 # < 0.5 means triangulation is more important
        self.localization_filter = LocalizationFilter()

    def _read_default_parameters(self) -> None:
        try:
            parameters = JsoncParser.parse_file(PATH_TO_PARAMETERS_FILE)
            for key in parameters:
                if key in self.parameters:
                    self.parameters[key] = parameters[key]["default"]
        except Exception as e:
            self.get_logger().error(f"Error reading parameters file: {e}")

    def _read_camera_config(self) -> dict:
        with open(CAMERA_CONFIG, 'r') as file:
            return yaml.safe_load(file)

    def _heading_callback(self, msg: Float32) -> None:
        # Heading input is degrees counterclockwise from east. Convert to radians
        with self.position_lock:
            self.current_position["head"] = np.radians(msg.data)
            self.valid_heading = True

    def _position_callback(self, msg: NavSatFix) -> None:
        with self.position_lock:
            if not self.valid_origin_position:
                self.origin_position["latitude"] = msg.latitude
                self.origin_position["longitude"] = msg.longitude
                self.origin_position["altitude"] = 0
                self.valid_origin_position = True
            if self.valid_heading:
                enu = geodetic2enu(msg.latitude, msg.longitude, self.cam_list[0]["altitude"], self.origin_position["latitude"],
                                   self.origin_position["longitude"], self.origin_position["altitude"])
                forward = self.cam_list[0]["gps_dist"]
                right = 0 - self.cam_list[0]["baseline"] / 2 # using the left camera.

                d_x = np.cos(self.current_position["head"]) * forward + np.sin(self.current_position["head"]) * right
                d_y = np.sin(self.current_position["head"]) * forward - np.cos(self.current_position["head"]) * right
                self.current_position["x"] = enu[0] + d_y
                self.current_position["y"] = enu[1] + d_x
                self.current_position["z"] = self.cam_list[0]["altitude"] # We could set it to enu[2]

    def _localization_parameters_callback(self, msg: String) -> None:
        new_parameters_json = json.loads(msg.data)
        # TODO: change to if (key in new_parameters)...
        for key in new_parameters_json:
            match (key):
                case "buffer_window_size":
                    self._update_buffer_window(new_parameters_json[key])
                case "iou_threshold":
                    self._update_iou_threshold(new_parameters_json[key])
                case "update_rate":
                    self._update_publish_frequency(new_parameters_json[key])
                case _:
                    self.get_logger().warn(f"Parameter {key} not recognized, ignoring")

    def _object_detection_callback(self, msg: ObjectDetectionResultsList) -> None:
        if not self.valid_origin_position or not self.valid_heading:
            return
        with self.position_lock:
            # Copy position data so it doesn't change mid-calculation
            curr_pos = {
                "x": self.current_position["x"],
                "y": self.current_position["y"],
                "z": self.current_position["z"],
                "head": self.current_position["head"]
            }
        frame_results = msg.detection_results
        stereo_objs: list[list[BBox]] = []
        # Use the right frame for stereo only. Use the left as the primary and for triangulation
        for i in range(len(frame_results)):
            stereo_objs.append([])
            obj_list = frame_results[i].detection_results
            for obj in obj_list:
                stereo_objs[i].append(BBox.from_ros(obj))
        stereo_results = self.stereo_matcher.process_stereo(stereo_objs[0], stereo_objs[1], curr_pos)
        triangulation_results = self.triangulator.triangulate(stereo_objs[0], curr_pos)
        merged_results = self._merge_triangulation_and_stereo(triangulation_results, stereo_results)
        frustum = self._calc_frustum(curr_pos)
        filtered_results = self.localization_filter.filter_results(frustum, msg.frame_num, merged_results)
        self._publish_results(filtered_results)

    def _merge_triangulation_and_stereo(self, triangulation_results: LocalizationResultsMap,
                                        stereo_results: LocalizationResultsMap) -> LocalizationResultsMap:
        # Merge triangulation into stereo. Take weighted average
        for oid, (cid, class_name, pos) in triangulation_results.items():
            if oid in stereo_results:
                new_pos = stereo_results[oid][2] * self.stereo_weight + pos * (1 - self.stereo_weight)
                stereo_results[oid] = (cid, class_name, new_pos)
            else:
                stereo_results[oid] = (cid, class_name, pos)
        return stereo_results

    def _calc_frustum(self, curr_pos: dict[float, float, float, float]) -> Frustum:
        # For now assume camera is level
        forward = np.array([ # normalized forward vector of the camera
            np.cos(curr_pos["head"]),
            np.sin(curr_pos["head"]),
            0])
        right = np.array([ # normalized right vector of the camera
            np.cos(curr_pos["head"] - np.pi / 2),
            np.sin(curr_pos["head"] - np.pi / 2),
            0])
        up = np.array([0, 0, 1]) # normalized up vector of the camera
        position = np.array([curr_pos["x"], curr_pos["y"], curr_pos["z"]])
        near_clip = 0.5 # distance to close end of frustum
        far_clip = 2000 # distance to far end of frustum. would need real testing
        vfov = 2 * np.arctan(self.cam_list[0]["height"] / 2 / self.cam_list[0]["focal_px"])
        height_near = 2 * near_clip * np.tan(vfov / 2)
        width_near = height_near * self.cam_list[0]["width"] / self.cam_list[0]["height"]
        height_far = 2 * far_clip * np.tan(vfov / 2)
        width_far = height_far * self.cam_list[0]["width"] / self.cam_list[0]["height"]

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

    def _update_buffer_window(self, new_buffer_window: int) -> None:
        self.triangulator.buffer_window = new_buffer_window
        self.parameters["buffer_window_size"] = new_buffer_window
        self.info_callback(f"Updated buffer window to {new_buffer_window}")

    def _update_iou_threshold(self, new_iou_threshold: float) -> None:
        self.triangulator.iou_threshold = new_iou_threshold
        self.parameters["iou_threshold"] = new_iou_threshold
        self.info_callback(f"Updated IOU threshold to {new_iou_threshold}")

    def _publish_results(self, results: LocalizationResultsMap) -> None:
        msg = LocalizationResults()
        msg.localization_results = []
        for oid, (cid, class_name, pos) in results.items():
            localized_object = LocalizedObject()
            localized_object.oid = oid
            localized_object.cid = cid
            localized_object.class_name = class_name
            obj_pos = enu2geodetic(pos[0], pos[1], pos[2], self.origin_position['latitude'],
                                   self.origin_position['longitude'], self.origin_position['altitude'])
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
