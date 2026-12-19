import hashlib
import json
import os
from collections.abc import Generator
from pathlib import Path
from typing import Any
from urllib.parse import urljoin

import numpy as np
import numpy.typing as npt
import requests

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from autoboat_msgs.msg import VESCTelemetryData, WaypointList
from geometry_msgs.msg import Twist, Vector3
from sensor_msgs.msg import JointState, NavSatFix
from std_msgs.msg import Bool, Float32, Int32, String, UInt8MultiArray

from .autopilot_library.utils.constants import (
    QOS_AUTOPILOT_PARAMETER_CONFIG_PATH,
    TELEMETRY_SERVER_URL,
    MotorboatControlModes,
    SailboatAutopilotStates,
    SailboatControlModes,
    TelemetryNodeModes,
    TelemetryStatus,
)
from .autopilot_library.utils.position import Position
from .autopilot_library.utils.telemetry_payloads import (
    BoatStatusPayload,
    DifferentialThrustMotorboatStatusPayload,
    MotorboatStatusPayload,
    SailboatStatusPayload,
)
from .autopilot_library.utils.utils_function_library import cartesian_vector_to_polar, get_distance_between_positions


class TelemetryNode(Node):
    """
    This ROS node collects information from multiple topics and transmits it to
    the groundstation via the telemetry server. It also receives commands and
    parameters from the groundstation to control the autopilot.

    Inherits
    -------
    :class:`rclpy.node.Node`
    """

    def __init__(self) -> None:
        super().__init__("telemetry")

        self.current_waypoints: list[tuple[float, float]] = []
        self.current_waypoint_index: int = 0

        # the obstacle-avoiding path planned by the autopilot, and the raw obstacle
        # GeoJSON the telemetry server last gave us (serialized, used to detect changes)
        self.planned_path: list[NavSatFix] = []
        self.obstacles_geojson: str = ""

        # see https://docs.ros.org/en/noetic/api/sensor_msgs/html/msg/NavSatFix.html
        self.position = NavSatFix(latitude=0.0, longitude=0.0)
        self.velocity_vector: npt.NDArray[np.float64] = np.zeros(2, dtype=np.float64)
        self.speed: float = 0.0
        self.heading: float = 0.0
        self.desired_heading: float = 0.0

        self.desired_sail_angle: float = 0.0
        self.desired_rudder_angle: float = 0.0
        self.current_sail_angle: float = 0.0
        self.current_rudder_angle: float = 0.0
        self.rudder_angle_error: float = 0.0
        self.sail_angle_error: float = 0.0

        self.apparent_wind_vector: npt.NDArray[np.float64] = np.zeros(2, dtype=np.float64)
        self.apparent_wind_speed: float = 0.0
        self.apparent_wind_angle: float = 0.0

        self.true_wind_vector: npt.NDArray[np.float64] = np.zeros(2, dtype=np.float64)
        self.true_wind_speed: float = 0.0
        self.true_wind_angle: float = 0.0

        self.base64_encoded_current_rgb_image: str = None

        self.vesc_telemetry_data_rpm: float = 0.0
        self.vesc_telemetry_data_duty_cycle: float = 0.0
        self.vesc_telemetry_data_amp_hours: float = 0.0
        self.vesc_telemetry_data_amp_hours_charged: float = 0.0
        self.vesc_telemetry_data_current_to_vesc: float = 0.0
        self.vesc_telemetry_data_voltage_to_motor: float = 0.0
        self.vesc_telemetry_data_voltage_to_vesc: float = 0.0
        self.vesc_telemetry_data_wattage_to_motor: float = 0.0
        self.vesc_telemetry_data_time_since_vesc_startup_in_ms: float = 0.0
        self.vesc_telemetry_data_motor_temperature: float = 0.0
        self.vesc_telemetry_data_vesc_temperature: float = 0.0
        self.port_propeller_rpm: float = 0.0
        self.starboard_propeller_rpm: float = 0.0

        self.logger = self.get_logger()

        self.boat_status_session = requests.Session()
        self.autopilot_parameters_session = requests.Session()
        self.waypoints_session = requests.Session()
        self.obstacles_session = requests.Session()
        self.path_session = requests.Session()


        self.telemetry_node_mode: TelemetryNodeModes = None

        self.autopilot_parameters: dict[str, Any] = {}
        self.autopilot_parameters_loaded: bool = False

        self.create_subscription(
            String, "/autopilot_parameter_config_path", self.autopilot_parameter_config_path_callback,
            QOS_AUTOPILOT_PARAMETER_CONFIG_PATH
        )

        # rclpy.spin_once simply waits until it can execute a single callback from a subscriber. We want to wait until the
        # autopilot parameters are passed to the telemetry node. The only callback set up is the autopilot_parameter_config_path,
        # so thats the only one that can execute here and once it executes it will set the self.autopilot_parameters_loaded,
        # self.telemetry_node_mode, and self.autopilot_parameters variables.
        while not self.autopilot_parameters_loaded:
            rclpy.spin_once(self)


        self.boat_control_mode: SailboatControlModes | MotorboatControlModes = None
        if self.telemetry_node_mode == TelemetryNodeModes.SAILBOAT:
            self.boat_control_mode = SailboatControlModes.DISABLED
            self.boat_autopilot_state = SailboatAutopilotStates.DOWNWIND_SAILING

        elif self.telemetry_node_mode in {
            TelemetryNodeModes.MOTORBOAT,
            TelemetryNodeModes.DIFFERENTIAL_THRUST_MOTORBOAT,
        }:
            self.boat_control_mode = MotorboatControlModes.DISABLED

        else:
            raise Exception("Unsupported telemetry node mode.")


        self.instance_id = self.create_telemetry_server_instance(self.autopilot_parameters, self.telemetry_node_mode)

        self.instance_id_publisher = self.create_publisher(Int32, "/telemetry_node_instance_id", 10)

        status_callback_group = MutuallyExclusiveCallbackGroup()
        polling_callback_group = MutuallyExclusiveCallbackGroup()

        self.create_timer(0.01, self.update_boat_status, callback_group=status_callback_group)
        self.create_timer(0.5, self.update_waypoints_from_telemetry, callback_group=polling_callback_group)
        self.create_timer(0.5, self.update_autopilot_parameters_from_telemetry, callback_group=polling_callback_group)
        self.create_timer(0.5, self.update_obstacles_from_telemetry, callback_group=polling_callback_group)
        self.create_timer(0.5, self.publish_telemetry_node_instance_id)


        self.autopilot_parameters_publisher = self.create_publisher(String, "/autopilot_parameters", 10)
        self.sensors_parameters_publisher = self.create_publisher(String, "/sensors_parameters", 10)

        self.waypoints_list_publisher = self.create_publisher(WaypointList, "/waypoint_list", 10)
        self.obstacles_geojson_publisher = self.create_publisher(String, "/obstacles_geojson", 10)
        self.waypoints_is_empty_publisher = self.create_publisher(Bool, "/waypoints_is_empty", 10)

        self.create_subscription(Float32, "/desired_heading", self.desired_heading_callback, 10)
        self.create_subscription(WaypointList, "/waypoint_path", self.planned_path_callback, qos_profile_sensor_data)

        self.create_subscription(Int32, "/current_waypoint_index", self.current_waypoint_index_callback, 10)
        self.create_subscription(String, "/boat_autopilot_state", self.boat_autopilot_state_callback, qos_profile_sensor_data)
        self.create_subscription(String, "/boat_control_mode", self.boat_control_mode_callback, qos_profile_sensor_data)

        self.create_subscription(Float32, "/desired_sail_angle", self.desired_sail_angle_callback, qos_profile_sensor_data)
        self.create_subscription(Float32, "/desired_rudder_angle", self.desired_rudder_angle_callback, qos_profile_sensor_data)

        # new current measurements for analysis / error tracking
        self.create_subscription(Float32, "/current_sail_angle", self.current_sail_angle_callback, qos_profile_sensor_data)
        self.create_subscription(Float32, "/current_rudder_angle", self.current_rudder_angle_callback, qos_profile_sensor_data)

        self.create_subscription(
            UInt8MultiArray,
            "/object_detection_image",
            self.camera_rgb_image_callback,
            qos_profile_sensor_data,
            callback_group=status_callback_group,
        )

        self.create_subscription(NavSatFix, "/position", self.position_callback, qos_profile_sensor_data)
        self.create_subscription(
            JointState,
            "/world/motorboat_model/model/my_ship/joint_state",
            self.joint_state_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(Twist, "/velocity", self.velocity_callback, qos_profile_sensor_data)
        self.create_subscription(Float32, "/heading", self.heading_callback, qos_profile_sensor_data)
        self.create_subscription(Vector3, "/apparent_wind_vector", self.apparent_wind_vector_callback, qos_profile_sensor_data)
        self.create_subscription(
            VESCTelemetryData, "/vesc_telemetry_data", self.vesc_telemetry_data_callback, qos_profile_sensor_data
        )


    def create_telemetry_server_instance(self, autopilot_parameters: dict, telemetry_node_mode: TelemetryNodeModes) -> int:
        """
        Performs all of the setup required to setup the telemetery server instance associated with this
        telemetry node.

        Parameters
        ----------
        autopilot_parameters
            The current autopilot parameters

        Returns
        -------
        `int`
            The id for the telemetry server instance that was just created. This is needed to interact with the
            telemetry server, since the telemetry server needs to know which instance you want to post to or
            access data from.
        """

        instance_id: int = ""

        if telemetry_node_mode == TelemetryNodeModes.SAILBOAT:
            boat_status_mapping = SailboatStatusPayload.construct_mapping()

        elif telemetry_node_mode == TelemetryNodeModes.MOTORBOAT:
            boat_status_mapping = MotorboatStatusPayload.construct_mapping()

        elif telemetry_node_mode == TelemetryNodeModes.DIFFERENTIAL_THRUST_MOTORBOAT:
            boat_status_mapping = DifferentialThrustMotorboatStatusPayload.construct_mapping()

        else:
            raise Exception("Unsupported telemetry node mode.")


        autopilot_parameters_string = json.dumps(autopilot_parameters, sort_keys=True, separators=(",", ":")).encode("utf-8")
        config_hash = hashlib.sha256(autopilot_parameters_string).hexdigest()

        for response, status in self.get_raw_response_from_telemetry_server("instance_manager/create", self.boat_status_session):
            if status != TelemetryStatus.SUCCESS or not isinstance(response, int):
                continue

            instance_id = response

            # set username
            username = os.environ.get("USER", default="Unkown User")
            if username:
                url = f"instance_manager/set_user/{instance_id}"
                self.send_raw_data_to_telemetry_server(url, username, self.boat_status_session)

            # set mapping for boat status payload
            url = f"boat_status/set_mapping/{instance_id}"
            self.send_raw_data_to_telemetry_server(url, boat_status_mapping, self.boat_status_session)

            # set initial boat status so that the groundstation has something to
            # display while the telemetry node is still gathering data
            boat_status = self.construct_boat_status_payload()
            url = f"boat_status/set_fast/{instance_id}"
            self.send_raw_data_to_telemetry_server(url, boat_status, self.boat_status_session)

            # check if the config hash already exists on the server to avoid sending over all the parameters again if it does
            does_hash_exist: bool = False
            for hash_response, hash_status in self.get_raw_response_from_telemetry_server(
                f"autopilot_parameters/get_hash_exists/{config_hash}", self.autopilot_parameters_session
            ):
                if hash_status == TelemetryStatus.SUCCESS:
                    does_hash_exist = hash_response
                    break

            if not does_hash_exist:
                url = f"autopilot_parameters/set_default/{instance_id}"
                self.send_raw_data_to_telemetry_server(url, autopilot_parameters, self.autopilot_parameters_session)

            # if hash exists on server, just set the default from that hash
            # to avoid sending over all the parameters again
            else:
                url = f"autopilot_parameters/set_default_from_hash/{instance_id}"
                self.send_raw_data_to_telemetry_server(url, config_hash, self.autopilot_parameters_session)

            self.logger.info(f"Telemetry node instance ID: {instance_id}")
            self.logger.info(f"Using hash: {config_hash}")

            break

        return instance_id

    def publish_telemetry_node_instance_id(self) -> None:
        """
        Publishes the telemetry node instance ID to the `/telemetry_node_instance_id` topic.
        This is useful for other nodes that need to know the instance ID of the telemetry node.
        """

        self.instance_id_publisher.publish(Int32(data=self.instance_id))

    def camera_rgb_image_callback(self, camera_rgb_image: UInt8MultiArray) -> None:
        """
        Callback function for the camera RGB image topic.

        Parameters
        ----------
        camera_rgb_image
            The current RGB image from the boat's camera.
        """

        image = bytes(camera_rgb_image.data)
        self.send_raw_data_to_telemetry_server(
            f"boat_status/set_image/{self.instance_id}",
            data=image,
            session=self.boat_status_session,
        )

    def position_callback(self, position: NavSatFix) -> None:
        """
        Callback function for the position topic. Updates the boat's current position.

        Parameters
        ----------
        position
            The current position of the boat.
        """
        self.position = position

    def velocity_callback(self, velocity_vector: Twist) -> None:
        """
        Callback function for the velocity topic. Updates the boat's current velocity vector and speed.

        Parameters
        ----------
        velocity_vector
            The current velocity vector of the boat.
        """
        self.velocity_vector = np.array([velocity_vector.linear.x, velocity_vector.linear.y], dtype=np.float64)
        self.speed = np.linalg.norm(self.velocity_vector)

    def heading_callback(self, heading: Float32) -> None:
        """
        Callback function for the heading topic. Updates the boat's current heading.

        Parameters
        ----------
        heading
            The current heading of the boat.
        """
        self.heading = heading.data

    def apparent_wind_vector_callback(self, apparent_wind_vector: Vector3) -> None:
        """
        Callback function for the apparent wind vector topic. Updates the boat's current apparent wind vector, speed, and angle.

        Parameters
        ----------
        apparent_wind_vector
            The current apparent wind vector of the boat.
        """
        self.apparent_wind_vector = np.array([apparent_wind_vector.x, apparent_wind_vector.y], dtype=np.float64)

        self.apparent_wind_speed, self.apparent_wind_angle = cartesian_vector_to_polar(
            apparent_wind_vector.x, apparent_wind_vector.y
        )

    def desired_heading_callback(self, desired_heading: Float32) -> None:
        """
        Callback function for the desired heading topic. Updates the boat's desired heading.

        Parameters
        ----------
        desired_heading
            The desired heading of the boat.
        """
        self.desired_heading = desired_heading.data

    def vesc_telemetry_data_callback(self, vesc_telemetry_data: VESCTelemetryData) -> None:
        """
        Callback function for the VESC telemetry data topic. Updates the boat's current VESC telemetry data.

        Parameters
        ----------
        vesc_telemetry_data
            The current VESC telemetry data of the boat.
        """
        self.vesc_telemetry_data_rpm = vesc_telemetry_data.rpm
        self.vesc_telemetry_data_duty_cycle = vesc_telemetry_data.duty_cycle
        self.vesc_telemetry_data_amp_hours = vesc_telemetry_data.amp_hours
        self.vesc_telemetry_data_amp_hours_charged = vesc_telemetry_data.amp_hours_charged
        self.vesc_telemetry_data_current_to_vesc = vesc_telemetry_data.current_to_vesc
        self.vesc_telemetry_data_voltage_to_motor = vesc_telemetry_data.voltage_to_motor
        self.vesc_telemetry_data_voltage_to_vesc = vesc_telemetry_data.voltage_to_vesc
        self.vesc_telemetry_data_wattage_to_motor = vesc_telemetry_data.wattage_to_motor
        self.vesc_telemetry_data_time_since_vesc_startup_in_ms = vesc_telemetry_data.time_since_vesc_startup_in_ms
        self.vesc_telemetry_data_motor_temperature = vesc_telemetry_data.motor_temperature
        self.vesc_telemetry_data_vesc_temperature = vesc_telemetry_data.vesc_temperature

    def current_waypoint_index_callback(self, current_waypoint_index: Int32) -> None:
        """
        Callback function for the current waypoint index topic. Updates the boat's current waypoint index.

        Parameters
        ----------
        current_waypoint_index
            The current waypoint index of the boat.
        """
        self.current_waypoint_index = current_waypoint_index.data

    def boat_autopilot_state_callback(self, boat_autopilot_state: String) -> None:
        """
        Callback function for the boat autopilot state topic. Updates the boat's current autopilot state.

        Parameters
        ----------
        boat_autopilot_state
            The current full autonomy maneuver of the boat.
        """
        if self.telemetry_node_mode == TelemetryNodeModes.SAILBOAT:
            self.boat_autopilot_state = SailboatAutopilotStates[boat_autopilot_state.data]

        elif self.telemetry_node_mode in {
            TelemetryNodeModes.MOTORBOAT,
            TelemetryNodeModes.DIFFERENTIAL_THRUST_MOTORBOAT,
        }:
            self.boat_autopilot_state = SailboatAutopilotStates.NA

        else:
            raise Exception("Unsupported telemetry node mode.")

    def boat_control_mode_callback(self, boat_control_mode: String) -> None:
        """
        Callback function for the boat control mode topic. Updates the boat's current control mode.

        Parameters
        ----------
        boat_control_mode
            The current control mode of the boat.
        """

        if self.telemetry_node_mode == TelemetryNodeModes.SAILBOAT:
            self.boat_control_mode = SailboatControlModes[boat_control_mode.data]

        elif self.telemetry_node_mode in {
            TelemetryNodeModes.MOTORBOAT,
            TelemetryNodeModes.DIFFERENTIAL_THRUST_MOTORBOAT,
        }:
            self.boat_control_mode = MotorboatControlModes[boat_control_mode.data]

        else:
            raise Exception("Unsupported telemetry node mode.")

    def desired_sail_angle_callback(self, desired_sail_angle: Float32) -> None:
        """
        Callback function for the desired sail angle topic. Updates the boat's desired sail angle.

        Parameters
        ----------
        desired_sail_angle
            The desired sail angle of the boat.
        """

        self.desired_sail_angle = desired_sail_angle.data

    def desired_rudder_angle_callback(self, desired_rudder_angle: Float32) -> None:
        """
        Callback function for the desired rudder angle topic. Updates the boat's desired rudder angle.

        Parameters
        ----------
        desired_rudder_angle
            The desired rudder angle of the boat.
        """

        self.desired_rudder_angle = desired_rudder_angle.data

    def current_sail_angle_callback(self, current_sail_angle: Float32) -> None:
        """
        Callback function for the current sail angle topic. Updates the boat's current sail angle.

        Parameters
        ----------
        current_sail_angle
            The current sail angle of the boat.
        """

        self.current_sail_angle = current_sail_angle.data

    def current_rudder_angle_callback(self, current_rudder_angle: Float32) -> None:
        """
        Callback function for the current rudder angle topic. Updates the boat's current rudder angle.

        Parameters
        ----------
        current_rudder_angle
            The current rudder angle of the boat.
        """

        self.current_rudder_angle = current_rudder_angle.data


    def autopilot_parameter_config_path_callback(self, autopilot_parameter_config_path: String) -> None:
        """
        Callback function for the autopilot parameter config path topic.
        Updates the boat's autopilot parameters from the new config path.

        Parameters
        ----------
        autopilot_parameter_config_path
            The new config path for the autopilot parameters.
        """

        parameters_path = Path(autopilot_parameter_config_path.data)

        if parameters_path.stem in {
            "sailboat_default_parameters",
            "motorboat_default_parameters",
            "differential_thrust_motorboat_default_parameters",
        }:
            with open(file=parameters_path, mode="r", encoding="utf-8") as parameters_file:
                self.autopilot_parameters = json.load(parameters_file)

            self.logger.info(f"Loaded autopilot parameters from config path: {parameters_path}")

            if parameters_path.stem == "sailboat_default_parameters":
                self.telemetry_node_mode = TelemetryNodeModes.SAILBOAT

            elif parameters_path.stem == "motorboat_default_parameters":
                self.telemetry_node_mode = TelemetryNodeModes.MOTORBOAT

            elif parameters_path.stem == "differential_thrust_motorboat_default_parameters":
                self.telemetry_node_mode = TelemetryNodeModes.DIFFERENTIAL_THRUST_MOTORBOAT

            else:
                raise Exception("Unsupported autopilot parameter config file.")


            self.autopilot_parameters_loaded = True

        else:
            self.logger.warning(
                f"Unrecognized autopilot parameters config file name: {parameters_path.stem}. "
                f"Cannot determine whether in sailboat or motorboat mode."
            )



    def update_boat_status(self) -> None:
        """Gathers the boat's current status and sends it to the telemetry server."""

        boat_status = self.construct_boat_status_payload()
        if boat_status is not None:
            self.send_raw_data_to_telemetry_server(
                f"boat_status/set_fast/{self.instance_id}",
                boat_status,
                self.boat_status_session,
            )

        else:
            self.logger.warning(
                "Failed to construct boat status payload, likely because boat is not in "
                "sailboat or motorboat mode. Boat status payload will not be sent to telemetry server."
            )


    def update_waypoints_from_telemetry(self) -> None:
        """Updates the boat's current waypoints from the telemetry server and publishes them over ROS."""

        route = f"waypoints/is_empty/{self.instance_id}"
        for is_empty, status in self.get_raw_response_from_telemetry_server(route, self.waypoints_session):
            if status == TelemetryStatus.SUCCESS and isinstance(is_empty, int):
                self.waypoints_is_empty_publisher.publish(Bool(data=bool(is_empty)))
                self.current_waypoints = [] if is_empty else self.current_waypoints

                break

        route = f"waypoints/get_new/{self.instance_id}"
        for new_waypoints, status in self.get_raw_response_from_telemetry_server(route, self.waypoints_session):
            if status == TelemetryStatus.SUCCESS and isinstance(new_waypoints, list):
                self.current_waypoints = new_waypoints
                waypoints_nav_sat_fix_list = [
                    NavSatFix(latitude=float(waypoint[0]), longitude=float(waypoint[1])) for waypoint in self.current_waypoints
                ]
                self.waypoints_list_publisher.publish(WaypointList(waypoints=waypoints_nav_sat_fix_list))

                break


    def update_autopilot_parameters_from_telemetry(self) -> None:
        """Updates the boat's current autopilot parameters from the telemetry server and publishes them over ROS."""

        route = f"autopilot_parameters/get_new/{self.instance_id}"
        for new_autopilot_parameters, status in self.get_raw_response_from_telemetry_server(
            route, self.autopilot_parameters_session
        ):
            if status == TelemetryStatus.SUCCESS and isinstance(new_autopilot_parameters, dict):
                self.autopilot_parameters = new_autopilot_parameters

                # update the ROS2 topic so that the autopilot actually knows what the new parameters are
                serialized_autopilot_parameters_string = String(data=json.dumps(self.autopilot_parameters))
                self.autopilot_parameters_publisher.publish(serialized_autopilot_parameters_string)

                break


    def update_obstacles_from_telemetry(self) -> None:
        """Updates the boat's current obstacles from the telemetry server and publishes them over ROS."""

        route = f"obstacles/get_new/{self.instance_id}"
        for new_obstacles, status in self._get_raw_response_without_retry(route, self.obstacles_session):
            if status != TelemetryStatus.SUCCESS or new_obstacles is None:
                break

            new_obstacles_json = json.dumps(new_obstacles, sort_keys=True, separators=(",", ":"))
            self.obstacles_geojson = new_obstacles_json
            self.obstacles_geojson_publisher.publish(String(data=self.obstacles_geojson))
            
            break


    def planned_path_callback(self, planned_path: WaypointList) -> None:
        """
        Callback function for the ``/waypoint_path`` topic, published by the autopilot after it
        plans an obstacle-avoiding path. The path is remembered so that telemetry reports the
        distance to the next waypoint along the path the boat is actually following, and it is
        forwarded to the telemetry server so the groundstation can display it.
        """

        self.planned_path = list(planned_path.waypoints)

        path_coordinates = [[waypoint.latitude, waypoint.longitude] for waypoint in self.planned_path]
        self._send_raw_data_without_retry(f"path/set/{self.instance_id}", path_coordinates, self.path_session)


    def get_raw_response_from_telemetry_server(
        self, route: str, session: requests.Session
    ) -> Generator[tuple[Any, TelemetryStatus], None, None]:
        """
        This is essentially just a helper function to send a GET request to a specific telemetry server route
        and automatically retry if it cannot connect to that route.

        Parameters
        ----------
        route
            The specific route on the telemetry server to send the GET request to.
        session
            The requests session to use for the GET request.

        Yields
        ------
        `tuple[Any, TelemetryStatus]`
            The raw response from the telemetry server and the status of the request.
        """

        url = urljoin(TELEMETRY_SERVER_URL, route)

        try:
            response = session.get(url=url, timeout=10)
            response.raise_for_status()

            yield response.json(), TelemetryStatus.SUCCESS

        except Exception as e:
            self.logger.error(f"Error: {e} \n Could not recieve data with telemetry server route {route}, retrying...")
            yield from self.get_raw_response_from_telemetry_server(route, session)

    def _get_raw_response_without_retry(
        self, route: str, session: requests.Session
    ) -> Generator[tuple[Any, TelemetryStatus], None, None]:
        """
        Sends a single GET request to a telemetry server route and yields the result once.

        Unlike :meth:`get_raw_response_from_telemetry_server`, this does not retry. It is used
        for the newer, optional routes (obstacles, planned path) whose server side may not
        exist yet: a missing route should be skipped, not retried forever, since a timer calls
        this method.

        Parameters
        ----------
        route
            The specific route on the telemetry server to send the GET request to.
        session
            The requests session to use for the GET request.

        Yields
        ------
        tuple[Any, TelemetryStatus]
            The raw response from the telemetry server and the status of the request.
        """

        url = urljoin(TELEMETRY_SERVER_URL, route)

        try:
            response = session.get(url=url, timeout=10)
            response.raise_for_status()

            yield response.json(), TelemetryStatus.SUCCESS

        except Exception as e:
            self.logger.error(f"Error: {e} \n Could not recieve data with telemetry server route {route}.")
            yield None, TelemetryStatus.FAILURE

    def _send_raw_data_without_retry(
        self,
        route: str,
        data: list,
        session: requests.Session,
    ) -> None:
        """
        Sends a single POST request to a telemetry server route without retrying.

        Mirrors :meth:`send_raw_data_to_telemetry_server` for list payloads, but does not
        retry, so an unimplemented route cannot stall the caller.

        Parameters
        ----------
        route
            The specific route on the telemetry server to send the POST request to.
        data
            The list payload to send.
        session
            The requests session to use for the POST request.
        """

        url = urljoin(TELEMETRY_SERVER_URL, route)

        try:
            response = session.post(url=url, json=data, timeout=10)
            response.raise_for_status()

        except Exception as e:
            self.logger.error(f"Error: {e} \n Could not send data with telemetry server route {route}.")

    def send_raw_data_to_telemetry_server(
        self,
        route: str,
        data: float | str | list | dict | bytes | BoatStatusPayload,
        session: requests.Session,
    ) -> None:
        """
        This is essentially just a helper function to send a POST request to a specific telemetry server route
        and automatically retry if it cannot connect to that route.

        Parameters
        ----------
        route
            The specific route on the telemetry server to send the POST request to.
        data
            The data to send in the POST request.
        session
            The requests session to use for the POST request.
        """

        url = urljoin(TELEMETRY_SERVER_URL, route)
        response = None

        try:
            if isinstance(data, bytes):
                response = session.post(url=url, files={"image": data}, timeout=10)

            elif isinstance(data, (float, int)):
                url += f"/{data}"
                response = session.post(url=url, timeout=10)

            elif isinstance(data, str):
                if " " in data:
                    data = data.replace(" ", "_")

                url += f"/{data}"
                response = session.post(url=url, timeout=10)

            elif isinstance(data, list):
                response = session.post(url=url, json=data, timeout=10)

            elif isinstance(data, BoatStatusPayload):
                response = session.post(url=url, data=bytes(data), timeout=10)

            else:
                response = session.post(url=url, json=json.dumps(data, separators=(",", ":"), indent=False), timeout=10)

            response.raise_for_status()

        except Exception as e:
            self.logger.error(f"Error: {e} \n Could not send data with telemetry server route {route}, retrying...")
            if response is not None:
                self.logger.error(f"Response content: {response.content}")

            self.send_raw_data_to_telemetry_server(route, data, session)



    def joint_state_callback(self, joint_state: JointState) -> None:
        """Track measured RPM for the port and starboard propellers."""
        for joint_name, angular_velocity in zip(joint_state.name, joint_state.velocity, strict=True):
            rpm = float(angular_velocity * 60.0 / (2.0 * np.pi))
            if joint_name == "port_propeller_joint":
                self.port_propeller_rpm = rpm
            elif joint_name == "starboard_propeller_joint":
                self.starboard_propeller_rpm = rpm

    def construct_boat_status_payload(
        self,
    ) -> SailboatStatusPayload | MotorboatStatusPayload | DifferentialThrustMotorboatStatusPayload | None:
        """
        Construct a status payload matching the configured boat mode.

        Note
        ----
        TODO This is bugged! You need to account for the velocity vector being measured globally
        rather than the apparent wind vector which is measured locally.

        Returns
        -------
        `SailboatStatusPayload | MotorboatStatusPayload | DifferentialThrustMotorboatStatusPayload | None`
            The constructed status payload, or `None` when no mode has been selected.
        """

        # TODO MAKE SURE THIS MATH IS RIGHT
        speed, velocity_angle = cartesian_vector_to_polar(self.velocity_vector[0], self.velocity_vector[1])
        global_velocity_angle = (velocity_angle - self.heading) % 360
        global_velocity_angle_rad = np.deg2rad(global_velocity_angle)

        local_velocity_vector = [
            speed * np.cos(global_velocity_angle_rad),
            speed * np.sin(global_velocity_angle_rad),
        ]

        self.true_wind_vector = self.apparent_wind_vector + local_velocity_vector
        self.true_wind_speed, self.true_wind_angle = cartesian_vector_to_polar(self.true_wind_vector[0], self.true_wind_vector[1])

        if self.planned_path and self.current_waypoint_index < len(self.planned_path):
            current_position = Position(
                longitude=self.position.longitude,
                latitude=self.position.latitude
            )

            next_waypoint = self.planned_path[self.current_waypoint_index]
            next_waypoint_position = Position(
                longitude=next_waypoint.longitude,
                latitude=next_waypoint.latitude
            )

            self.distance_to_next_waypoint = get_distance_between_positions(current_position, next_waypoint_position)

        elif self.current_waypoints != [] and self.current_waypoint_index < len(self.current_waypoints):
            current_position = Position(
                longitude=self.position.longitude,
                latitude=self.position.latitude
            )

            next_waypoint_position = Position(
                longitude=self.current_waypoints[self.current_waypoint_index][1],
                latitude=self.current_waypoints[self.current_waypoint_index][0]
            )

            self.distance_to_next_waypoint = get_distance_between_positions(current_position, next_waypoint_position)

        else:
            self.distance_to_next_waypoint = 0.0


        self.rudder_angle_error = float(self.desired_rudder_angle - self.current_rudder_angle)
        self.sail_angle_error = float(self.desired_sail_angle - self.current_sail_angle)

        base: dict[str, int | float] = {
            "latitude": self.position.latitude,
            "longitude": self.position.longitude,
            "distance_to_next_waypoint": self.distance_to_next_waypoint,
            "speed": self.speed,
            "velocity_x": self.velocity_vector[0],
            "velocity_y": self.velocity_vector[1],
            "desired_heading": self.desired_heading,
            "heading": self.heading,
            "desired_rudder_angle": self.desired_rudder_angle,
            "current_rudder_angle": self.current_rudder_angle,
            "rudder_angle_error": self.rudder_angle_error,
            "current_waypoint_index": self.current_waypoint_index,
            "boat_control_mode": self.boat_control_mode.value,
        }
        payload: SailboatStatusPayload | MotorboatStatusPayload | None = None

        if self.telemetry_node_mode == TelemetryNodeModes.SAILBOAT:
            payload = SailboatStatusPayload(
                boat_autopilot_state=self.boat_autopilot_state.value,
                true_wind_speed=self.true_wind_speed,
                true_wind_angle=self.true_wind_angle,
                apparent_wind_speed=self.apparent_wind_speed,
                apparent_wind_angle=self.apparent_wind_angle,
                current_sail_angle=self.current_sail_angle,
                desired_sail_angle=self.desired_sail_angle,
                sail_angle_error=self.sail_angle_error,
            )

        elif self.telemetry_node_mode == TelemetryNodeModes.MOTORBOAT:
            payload = MotorboatStatusPayload(
                rpm=self.vesc_telemetry_data_rpm,
                duty_cycle=self.vesc_telemetry_data_duty_cycle,
                amp_hours=self.vesc_telemetry_data_amp_hours,
                amp_hours_charged=self.vesc_telemetry_data_amp_hours_charged,
                current_to_vesc=self.vesc_telemetry_data_current_to_vesc,
                voltage_to_motor=self.vesc_telemetry_data_voltage_to_motor,
                voltage_to_vesc=self.vesc_telemetry_data_voltage_to_vesc,
                wattage_to_motor=self.vesc_telemetry_data_wattage_to_motor,
                time_since_vesc_startup=self.vesc_telemetry_data_time_since_vesc_startup_in_ms,
                motor_temperature=self.vesc_telemetry_data_motor_temperature,
                vesc_temperature=self.vesc_telemetry_data_vesc_temperature,
            )

        elif self.telemetry_node_mode == TelemetryNodeModes.DIFFERENTIAL_THRUST_MOTORBOAT:
            payload = DifferentialThrustMotorboatStatusPayload(
                rpm=self.vesc_telemetry_data_rpm,
                duty_cycle=self.vesc_telemetry_data_duty_cycle,
                amp_hours=self.vesc_telemetry_data_amp_hours,
                amp_hours_charged=self.vesc_telemetry_data_amp_hours_charged,
                current_to_vesc=self.vesc_telemetry_data_current_to_vesc,
                voltage_to_motor=self.vesc_telemetry_data_voltage_to_motor,
                voltage_to_vesc=self.vesc_telemetry_data_voltage_to_vesc,
                wattage_to_motor=self.vesc_telemetry_data_wattage_to_motor,
                time_since_vesc_startup=self.vesc_telemetry_data_time_since_vesc_startup_in_ms,
                motor_temperature=self.vesc_telemetry_data_motor_temperature,
                vesc_temperature=self.vesc_telemetry_data_vesc_temperature,
                port_propeller_rpm=self.port_propeller_rpm,
                starboard_propeller_rpm=self.starboard_propeller_rpm,
            )

        else:
            raise Exception("Unsupported telemetry node mode.")

        if payload is not None:
            for key, value in base.items():
                setattr(payload, key, value)

        return payload



    def should_terminate_callback(self, msg: Bool) -> None:
        """
        Callback function for the should terminate topic. Shuts down the ROS node if the message data is `True`.

        Parameters
        ----------
        msg
            The message indicating whether to terminate the node.
        """

        if msg.data:
            rclpy.shutdown()




def main() -> None:
    rclpy.init()
    telemetry_node = TelemetryNode()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(telemetry_node)
    try:
        executor.spin()
    finally:
        executor.shutdown()
        telemetry_node.destroy_node()
        rclpy.shutdown()
