import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from autoboat_msgs.msg import WaypointList
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String

from .autopilot_library.path_planner import PathPlanner
from .autopilot_library.utils.position import Position
from .autopilot_library.utils.utils_function_library import parse_polygons

ENABLED = True


class PathfindingNode(Node):


    def __init__(self) -> None:
        super().__init__("pathfinding")

        self.logger = self.get_logger()

        self.create_subscription(WaypointList, "/waypoint_list", self.waypoints_list_callback, 10)
        self.create_subscription(String, "/obstacles_geojson", self.obstacles_list_callback, qos_profile_sensor_data)
        self.create_subscription(NavSatFix, "/position", self.position_callback, qos_profile_sensor_data)

        self.planned_path_publisher = self.create_publisher(WaypointList, "/waypoint_path", 10)

        # default values
        self.position = Position(longitude=0.0,latitude=0.0)



       
        







        # pathfinding state: the user's mission waypoints, the obstacles to avoid, and
        # the planner that turns them into an obstacle-avoiding path for the autopilot
        self.mission_waypoints: list[Position] = []
        self.obstacles: list[list[Position]] = []
        self.path_planner = PathPlanner()
        self.position_received = False
        self.pending_replan = False
        self.waypoint_list = WaypointList()




    def waypoints_list_callback(self, waypoint_list: WaypointList) -> None:
        """
        Callback function that is called whenever there is a new waypoint list message.
        Converts the list of ROS2 ``NavSatFix`` objects to a list of ``Position`` objects,
        which are a custom datatype that has some useful helper methods.

        The waypoints are stored as the mission and an obstacle-avoiding path is planned
        through them, which is what is actually handed to the motorboat autopilot.

        Parameters
        ----------
        waypoint_list
            A ROS2 message that contains a list of waypoints as ``NavSatFix`` objects.
        """

        self.waypoint_list = waypoint_list


        self.get_logger().info(f"has received waypoint: {waypoint_list}")
        
        

        mission_waypoints = [
            Position(longitude=waypoint.longitude, latitude=waypoint.latitude) for waypoint in waypoint_list.waypoints
        ]
        if mission_waypoints:
            self.mission_waypoints = mission_waypoints
            self.pending_replan = True

            if (ENABLED):
                self.try_replan()

            else:
                self.planned_path_publisher.publish(waypoint_list)
            return





        elif len(waypoint_list.waypoints) == 0:
            self.mission_waypoints = []
            self.pending_replan = False
            self.planned_path_publisher.publish(
            WaypointList(waypoints=[])
            )
            self.get_logger().info("Waypoints cleared.")
            return


        

    def obstacles_list_callback(self, obstacle_geojson: String) -> None:
        """
        Callback function that is called whenever there is a new obstacle list message.

        The telemetry server sends a GeoJSON ``FeatureCollection``, so the polygons are
        extracted with :func:`parse_polygons`, which also flattens ``MultiPolygon``
        features. Each polygon's exterior ring is converted to ``Position`` objects and
        stored, then the path is re-planned so the boat avoids the new obstacles.

        Parameters
        ----------
        obstacle_geojson
            A ROS2 message that contains a GeoJSON string with the obstacle polygons.
        """

        obstacles: list[list[Position]] = [
            [Position(longitude=longitude, latitude=latitude) for longitude, latitude in polygon.exterior.coords]
            for polygon in parse_polygons(obstacle_geojson.data)
        ]

        # the telemetry node republishes the same obstacles on a timer, so only replan
        # when the obstacle set actually changes
        if obstacles == self.obstacles:
            return

        self.obstacles = obstacles
        self.pending_replan = True
        
        if (ENABLED):
            self.try_replan()
        else:
            self.planned_path_publisher.publish(self.waypoint_list)
        



    def position_callback(self, position: NavSatFix) -> None:
        """A callback function to get the current position of the boat."""
        was_first_fix = not self.position_received
        self.position = Position(longitude=position.longitude, latitude=position.latitude)
        self.last_gps_position_received_time = time.time()
        self.position_received = True
        if was_first_fix and self.pending_replan and ENABLED:
            self.try_replan()





    def try_replan(self) -> None:
        """
        Plans an obstacle-avoiding path through the mission waypoints and hands it to the
        motorboat autopilot, then publishes it on ``/waypoint_path``.

        Planning is deferred until a position has been received, since the path depends on
        where the boat currently is. If no path can be found the pending flag is left set so
        planning is retried as the boat moves or its understanding of the obstacles changes.
        """





        if not self.pending_replan or not self.position_received or not self.mission_waypoints:
            return

        planned_path = self.path_planner.plan_route(self.position, self.mission_waypoints, self.obstacles)

        if not planned_path:
            self.get_logger().warning("no path through the mission waypoints could be found")
            return

        self.pending_replan = False

        

        planned_navsatfixes = [
            NavSatFix(longitude=position.longitude, latitude=position.latitude) for position in planned_path
        ]
        self.planned_path_publisher.publish(WaypointList(waypoints=planned_navsatfixes))


        
        self.get_logger().info(f"sent waypoint: {planned_navsatfixes}")


        self.get_logger().info(f"planned a path with {len(planned_path)} points")



def main() -> None:
    rclpy.init()
    pathfinding_node = PathfindingNode()
    rclpy.spin(pathfinding_node)

    pathfinding_node.destroy_node()
    rclpy.shutdown()
