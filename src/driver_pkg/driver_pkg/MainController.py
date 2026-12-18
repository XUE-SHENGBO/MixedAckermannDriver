from rclpy.node import Node
import rclpy

from std_msgs.msg import Float64
from sensor_msgs.msg import JointState
class MainControllerNode(Node):
	def __init__(self):
		super().__init__('Main_Controller_Node')
		self.create_subscription(Float64,'/car/turning_radius',self.radius_input)
		self.create_subscription(Float64,'/car/target_speed',self.speed_input)

		front_torque_handle = self.create_publisher(Float64,'/car/sim_front_torque')
		rear_left_torque_handle = self.create_publisher(Float64,"/car/rear_left_wheel_torque")
		rear_right_torque_handle = self.create_publisher(Float64,"/car/rear_right_wheel_torque")

		self.create_subscription(JointState,"/car/joint_state",self.joint_analyzer)
	def radius_input(self):
		pass
	def speed_input(self):
		pass
	def joint_analyzer(self):
		pass
def main(args=None):
	rclpy.init(args=args)
	node = MainControllerNode()
	
	rclpy.add_node(node)
	
	try:
		rclpy.spin()
	finally:
		node.destroy_node()
		rclpy.shutdown()