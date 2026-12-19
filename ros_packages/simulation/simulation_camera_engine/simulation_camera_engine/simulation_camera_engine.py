import json
import random
from math import atan2, degrees, floor
from pathlib import Path
from random import gauss

import navpy
from scipy.spatial.transform import Rotation

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix

from autoboat_msgs.msg import ObjectDetectionFrameResults, ObjectDetectionResult, ObjectDetectionResultsList


class SimulationCameraEngine(Node):
    def __init__(self) -> None:
        super().__init__("simulation_camera_engine_node")

        parameters_path = Path(__file__).resolve().parent.parent / "config/simulation_camera_engine_config.json"
        with open(parameters_path, "r", encoding="utf-8") as parameters_file:
            camera_engine_config = json.load(parameters_file)

        self.camera_focal_length_meter = camera_engine_config["camera"]["focal_length_millimeter"] / 1000
        self.camera_max_detection_depth_meter = camera_engine_config["camera"]["max_detection_depth_meter"]
        self.camera_stereo_baseline_meter = camera_engine_config["camera"]["stereo_baseline_millimeter"] / 1000
        self.object_array = camera_engine_config["object_array"]
        self.probability_object_detection_fails = camera_engine_config["probability_object_detection_fails"]
        self.object_detection_noise_standard_deviation_pixels = camera_engine_config["object_detection_noise_standard_deviation_pixels"]

        self.camera_pixel_pitch_meter = camera_engine_config["camera"]["pixel_pitch_micrometer"] / 1000000
        camera_sensor_array_size_x_meter = camera_engine_config["camera"]["sensor_array_size_millimeter"]["x"] / 1000
        camera_sensor_array_size_y_meter = camera_engine_config["camera"]["sensor_array_size_millimeter"]["y"] / 1000

        self.camera_number_of_pixels_along_width = int(camera_sensor_array_size_x_meter / self.camera_pixel_pitch_meter)
        self.camera_number_of_pixels_along_height = int(camera_sensor_array_size_y_meter / self.camera_pixel_pitch_meter)

        self.simulation_transform_refresh_timer = self.create_timer(0.02, self.update_ros_topics)

        self.create_subscription(NavSatFix, "/position", self.position_callback, 10)
        self.create_subscription(Odometry, "/motorboat_simulation/odometry", self.odometry_callback, 10)

        self.object_detection_results_publisher = self.create_publisher(
            ObjectDetectionResultsList, "/object_detection_results", 10
        )

        self.odometry = Odometry()
        self.position = NavSatFix()

    def position_callback(self, position: NavSatFix) -> None:
        """A callback function to get the current position of the boat."""
        self.position = position

    def odometry_callback(self, odometry: Odometry) -> None:
        """A callback function to get the current odometry of the boat."""
        self.odometry = odometry
        
        
    def offset_camera_position(self, left_offset_meter: float) -> NavSatFix:
        """Compute the GPS position of a camera offset laterally (to the left) from self.position."""
        if left_offset_meter == 0.0:
            return self.position

        orientation = self.odometry.pose.pose.orientation
        rotation = Rotation.from_quat([orientation.x, orientation.y, orientation.z, orientation.w])

        # rotation matrix is in FLU->ENU format
        east_offset, north_offset, up_offset = rotation.apply([0.0, left_offset_meter, 0.0])

        # navpy.ned2lla returns NaN when both north and east offsets are zero
        if east_offset == 0.0 and north_offset == 0.0:
            offset_position = NavSatFix()
            offset_position.latitude = float(self.position.latitude)
            offset_position.longitude = float(self.position.longitude)
            offset_position.altitude = float(self.position.altitude + up_offset)
            return offset_position

        latitude, longitude, altitude = navpy.ned2lla(
            [north_offset, east_offset, -up_offset],
            self.position.latitude,
            self.position.longitude,
            self.position.altitude,
        )

        offset_position = NavSatFix()
        offset_position.latitude = float(latitude)
        offset_position.longitude = float(longitude)
        offset_position.altitude = float(altitude)
        return offset_position


    def compute_object_detection_results(self, position: NavSatFix) -> ObjectDetectionFrameResults:
        """
        Used by update_ros_topics and computes the object detection results for a single camera position.
        In a stereo camera setup, this is called individually for the left and right cameras.
        """
        
        twist = Twist()
        twist.linear = self.odometry.twist.twist.linear
        twist.angular = self.odometry.twist.twist.angular

        orientation = self.odometry.pose.pose.orientation
        rotation: Rotation = Rotation.from_quat([orientation.x, orientation.y, orientation.z, orientation.w])

        object_detection_results: list[ObjectDetectionResult] = []
        
        
        # Compute perspective projection
        # https://cseweb.ucsd.edu/classes/fa12/cse252A-a/lec4.pdf
        # https://www.cse.unr.edu/~bebis/CS791E/Notes/PerspectiveProjection.pdf
        for obj in self.object_array:
            local_y, local_x, local_down = navpy.lla2ned(
                obj["latitude"], obj["longitude"], 0,
                position.latitude, position.longitude, position.altitude
            )
            local_z = -1 * local_down

            object_location_relative_to_camera = rotation.apply([local_x, local_y, local_z], inverse=True)

            # Just to explain the coordinate scheme of object_location_relative_to_camera, the first element measures
            # the distance straight out of the camera, the second element measures the distance to the LEFT of where
            # the boat is facing, and the third element measures the distance above where the boat is facing
            # We will swap this right now to match most of the material online for perspective projection (see UNR notes) where
            # "Z" (third element) is the distance straight out of the camera, "X" (first element) is the distance to the left
            # of where the camera is facing, and "Y" (second element) is the distance above where the camera is facing.
            # This way, the vector simply reads [x, y, z].
            # TL:DR we are just transforming FLU to LUF coordinate scheme (forward, left, up to left, up, forward)
            object_location_relative_to_camera = [
                object_location_relative_to_camera[1],  # distance to the left of where the camera is facing
                object_location_relative_to_camera[2],  # distance above where the camera is facing
                object_location_relative_to_camera[0],  # distance straight out of the camera
            ]


            # This is the classic perspective projection formula found here:
            # https://www.scratchapixel.com/lessons/3d-basic-rendering/perspective-and-orthographic-projection-matrix/building-basic-perspective-projection-matrix.html
            # If you would like a slightly more advanced/ rigorous perspective, I would recommend looking at MIT's textbook where
            # they represent perspective projection as a homography transformation using homogeneous matrices/ coordinates:
            # https://visionbook.mit.edu/imaging_geometry.html
            f = self.camera_focal_length_meter
            x = object_location_relative_to_camera[0]
            y = object_location_relative_to_camera[1]
            z = object_location_relative_to_camera[2]
            object_location_on_camera_sensor_array_x = f * x / z
            object_location_on_camera_sensor_array_y = f * y / z

            object_pixel_location_x = floor(object_location_on_camera_sensor_array_x / self.camera_pixel_pitch_meter)
            object_pixel_location_x += gauss(mu=0, sigma=self.object_detection_noise_standard_deviation_pixels)

            object_pixel_location_y = floor(object_location_on_camera_sensor_array_y / self.camera_pixel_pitch_meter)
            object_pixel_location_y += gauss(mu=0, sigma=self.object_detection_noise_standard_deviation_pixels)

            # Make sure that we don't see any objects that are too far away or behind us.
            # Also make sure that we don't see any objects out of frame
            # Also check if the object is horizontally and vertically out of bounds
            # Also check if the object detection failed (ie the computer vision model wasn't able to find the object in frame)
            if (
                object_location_relative_to_camera[2] > self.camera_max_detection_depth_meter or
                object_location_relative_to_camera[2] < 0 or
                abs(object_pixel_location_x) > (self.camera_number_of_pixels_along_width / 2) or
                abs(object_pixel_location_y) > (self.camera_number_of_pixels_along_height / 2) or
                random.random() < self.probability_object_detection_fails
            ):
                continue

            # Shift X so 0 is the left edge and shift Y so 0 is the top edge which is the standard coordinate scheme\
            # This is the standard top left coordinate scheme for pixel indices
            # See: Figure 39.5 Convention 2 (n, m) coordinates https://visionbook.mit.edu/imaging_geometry.html#from-meters-to-pixels
            standard_pixel_x = (self.camera_number_of_pixels_along_width / 2) - object_pixel_location_x
            standard_pixel_y = (self.camera_number_of_pixels_along_height / 2) - object_pixel_location_y

            noisy_object_location_on_camera_sensor_array_x = object_pixel_location_x * self.camera_pixel_pitch_meter
            angle_to_object = -1 * degrees(atan2(noisy_object_location_on_camera_sensor_array_x, self.camera_focal_length_meter))


            object_detection_results.append(
                ObjectDetectionResult(
                    detector_confidence=1.0,
                    tracker_confidence=1.0,
                    x_position=float(standard_pixel_x),
                    y_position=float(standard_pixel_y),
                    object_id=0,
                    class_id=0,
                    angle_to_object=float(angle_to_object),
                )
            )

        return ObjectDetectionFrameResults(detection_results=object_detection_results)


        
    
    
    def update_ros_topics(self) -> None:
        """A periodically called function that publishes fake object detection data to the autopilot and triangulation engine."""
        half_baseline_meter = self.camera_stereo_baseline_meter / 2
        left_camera_position = self.offset_camera_position(half_baseline_meter)
        right_camera_position = self.offset_camera_position(-half_baseline_meter)

        left_frame_results = self.compute_object_detection_results(left_camera_position)
        right_frame_results = self.compute_object_detection_results(right_camera_position)

        self.object_detection_results_publisher.publish(
            ObjectDetectionResultsList(detection_results=[left_frame_results, right_frame_results])
        )




def main() -> None:
    rclpy.init()
    simulation_camera_engine_node = SimulationCameraEngine()
    rclpy.spin(simulation_camera_engine_node)
    simulation_camera_engine_node.destroy_node()
    rclpy.shutdown()
