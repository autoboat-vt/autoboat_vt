import numpy as np
import rclpy
from autoboat_msgs.msg import VESCControlData
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32, Float64

from .utils import cartesian_vector_to_polar, euler_from_quaternion


class AutopilotTransformNode(Node):

    def __init__(self) -> None:
        super().__init__("simulation_transform_node")

        self.simulation_transform_refresh_timer = self.create_timer(0.02, self.update_ros_topics)

        self.velocity_publisher = self.create_publisher(Twist, "/velocity", 10)
        self.heading_publisher = self.create_publisher(Float32, "/heading", 10)
        self.desired_rudder_angle_publisher = self.create_publisher(Float64, "/motorboat_simulation/desired_rudder_angle", 10)
        self.propeller_rpm_publisher = self.create_publisher(Float64, "/motorboat_simulation/desired_propeller_rpm", 10)
        self.port_propeller_rpm_publisher = self.create_publisher(Float64, "/motorboat_simulation/desired_port_propeller_rpm", 10)
        self.starboard_propeller_rpm_publisher = self.create_publisher(Float64, "/motorboat_simulation/desired_starboard_propeller_rpm", 10)
        self.current_rudder_angle_publisher = self.create_publisher(Float32, "/current_rudder_angle", 10)
        
        self.create_subscription(JointState, "/world/motorboat_model/model/my_ship/joint_state", self.joint_state_callback, 10)
        self.create_subscription(Odometry, "/motorboat_simulation/odometry", self.odometry_callback, 10)
        self.create_subscription(Float32, "/desired_rudder_angle", self.desired_rudder_callback, 10)
        self.create_subscription(
            VESCControlData, "/propeller_motor_control_struct", self.propeller_vesc_control_data_callback, qos_profile_sensor_data
        )
        self.create_subscription(
            VESCControlData, "/left_propeller_motor_control_struct", self.left_vesc_control_data_callback, qos_profile_sensor_data
        )
        self.create_subscription(
            VESCControlData, "/right_propeller_motor_control_struct", self.right_vesc_control_data_callback, qos_profile_sensor_data
        )

        self.velocity: Twist = Twist()
        self.speed: float = 0.0
        self.heading: float = 0.0
        self.odometry = Odometry()
        self.desired_rudder_angle: float = 0.0
        self.propeller_vesc_control_data: VESCControlData = VESCControlData()
        self.left_vesc_control_data: VESCControlData = VESCControlData()
        self.right_vesc_control_data: VESCControlData = VESCControlData()
        self.joint_state: JointState = JointState()
    

    def odometry_callback(self, odometry: Odometry) -> None:
        """A callback function to get the current odometry of the boat."""
        self.odometry = odometry

    def desired_rudder_callback(self, desired_rudder_angle: Float32) -> None:
        """A callback function to get the desired rudder angle of the boat."""
        self.desired_rudder_angle = np.deg2rad(float(desired_rudder_angle.data))
    
    def propeller_vesc_control_data_callback(self, vesc_control_data: VESCControlData) -> None:
        """Store the single propeller command from the standard motorboat autopilot."""
        self.propeller_vesc_control_data = vesc_control_data

    def left_vesc_control_data_callback(self, vesc_control_data: VESCControlData) -> None:
        """Store the port propeller command from the differential-thrust autopilot."""
        self.left_vesc_control_data = vesc_control_data

    def right_vesc_control_data_callback(self, vesc_control_data: VESCControlData) -> None:
        """Store the starboard propeller command from the differential-thrust autopilot."""
        self.right_vesc_control_data = vesc_control_data
    
    def joint_state_callback(self, joint_state: JointState) -> None:
        """A callback function to get the current joint states of the boat."""
        self.joint_state = joint_state

    def update_ros_topics(self) -> None:
        """
        A periodically called function that publishes data to the autopilot.
        This published data is in a format that the autopilot can natively understand and
        lets the autopilot node communicate with the gazebo simulation.
        """

        pose = self.odometry.pose.pose.orientation
        x = pose.x
        y = pose.y
        z = pose.z
        w = pose.w

        _, _, yaw = np.rad2deg(euler_from_quaternion(x,y,z,w))
        # yaw = np.arctan2(2*(w*z + x*y) , 1 - 2*(pow(x,2) + pow(y, 2))) * 180 / np.pi % 360
        self.heading = float(yaw)

        twist = Twist()
        twist.linear = self.odometry.twist.twist.linear
        twist.angular = self.odometry.twist.twist.angular
        velocity = twist
        self.velocity = velocity

        magnitude, direction = cartesian_vector_to_polar(self.velocity.linear.x,self.velocity.linear.y)

        direction += self.heading

        self.velocity.linear.x = float(magnitude* np.cos(np.deg2rad(float(direction))))
        self.velocity.linear.y = float(magnitude* np.sin(np.deg2rad(float(direction))))

        self.velocity_publisher.publish(self.velocity)

        current_rudder_angle = 0.0 if len(self.joint_state.position) == 0 else np.rad2deg(self.joint_state.position[0])

        
        self.heading_publisher.publish(Float32(data=yaw))
        self.desired_rudder_angle_publisher.publish(Float64(data=self.desired_rudder_angle))
        self.propeller_rpm_publisher.publish(Float64(data=float(self.propeller_vesc_control_data.control_value)))
        self.port_propeller_rpm_publisher.publish(Float64(data=float(self.left_vesc_control_data.control_value)))
        self.starboard_propeller_rpm_publisher.publish(Float64(data=float(self.right_vesc_control_data.control_value)))
        self.current_rudder_angle_publisher.publish(Float32(data=current_rudder_angle))



def main() -> None:
    rclpy.init()
    simulation_transform_node = AutopilotTransformNode()
    rclpy.spin(simulation_transform_node)
    simulation_transform_node.destroy_node()
    rclpy.shutdown()
