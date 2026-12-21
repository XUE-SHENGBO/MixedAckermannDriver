from rclpy.node import Node
from rclpy.executors import ExternalShutdownException

import rclpy

from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from std_msgs.msg import Bool
from rclpy.qos import qos_profile_default

import numpy as np

from driver_pkg.steering import SteeringGeometry

class AchermannSimulatorNode(Node):
    def __init__(self):
        super().__init__('Achermann_Simulator_Node')

        self.geometry = SteeringGeometry.from_config()
        self.K1 = self.geometry.pivot_track
        self.L = self.geometry.wheelbase
        #接受车辆四轮速度
        self.create_subscription(JointState,"/car/joint_state",self.joint_analyzer,qos_profile_default)
        self.wheel_speed = {}
        self.fl_v = None
        self.fr_v = None
        self.rl_v = None
        self.rr_v = None
        self.front_sim_torque = 0.0
        self.turning_radius = float("inf")

        #创建四轮扭矩发布对象
        self.flt_handle = self.create_publisher(Float64,"/car/front_left_wheel_torque",qos_profile_default)
        self.frt_handle = self.create_publisher(Float64,"/car/front_right_wheel_torque",qos_profile_default)
        self.rlt_handle = self.create_publisher(Float64,"/car/rear_left_wheel_torque",qos_profile_default)
        self.rrt_handle = self.create_publisher(Float64,"/car/rear_right_wheel_torque",qos_profile_default)

        #创建转向指令对象
        self.left_steering_handle = self.create_publisher(Float64,"/car/front_left_steering",qos_profile_default)
        self.right_steering_handle = self.create_publisher(Float64,"/car/front_right_steering",qos_profile_default)

        #接受上层模拟电机和转向半径
        self.create_subscription(Float64,"/car/turning_radius",self.turning_radius_receiver,qos_profile_default)
        self.create_subscription(Float64,"/car/sim_front_torque",self.front_torque_receiver,qos_profile_default)
        self.create_subscription(Bool,"/car/sim_differential_locked",self.lock_receiver,qos_profile_default)
        self.locked = False
        #发布模拟电机速度
        self.sim_front_speed_handle = self.create_publisher(Float64,'/car/sim_front_velocity',qos_profile_default)
        #发布循环
        self.create_timer(0.02,self.main_loop)
        #发布左右后电机速度
        self.rlv_pub = self.create_publisher(Float64,'/car/rear_left_velocity',qos_profile_default)
        self.rrv_pub = self.create_publisher(Float64,'/car/rear_right_velocity',qos_profile_default)


    def joint_analyzer(self,msg: JointState):
        self.wheel_speed.update(zip(msg.name, msg.velocity))
        self.fl_v = self.wheel_speed.get('front_left_steering_wheel_wheel_joint')
        self.fr_v = self.wheel_speed.get('front_right_steering_wheel_wheel_joint')
        self.rl_v = self.wheel_speed.get('rear_left_wheel_joint')
        self.rr_v = self.wheel_speed.get('rear_right_wheel_joint') 
    def turning_radius_receiver(self,msg):
        radius = self.geometry.clamp_radius(msg.data)
        if radius is not None:
            self.turning_radius = radius

    def front_torque_receiver(self,msg):
        self.front_sim_torque = msg.data

    def lock_receiver(self,msg):
        self.locked = msg.data

    def differential_simulator(self):
        #发布模拟电机速度
        if self.fl_v is not None and self.fr_v is not None:
            self.sim_front_speed = (self.fl_v + self.fr_v) / 2
            self.sim_front_speed_handle.publish(Float64(data=self.sim_front_speed))

        #模拟差速器分配扭矩
        if self.locked == False:
            flt = frt = self.front_sim_torque/2
        else:
            flt = frt = self.front_sim_torque/2 #没写出来,先保留接口
        #模拟转向角度
        curvature = 1.0 / self.turning_radius
        left_steering_angle = np.arctan2(self.L * curvature, 1 - self.K1 * curvature / 2)
        right_steering_angle = np.arctan2(self.L * curvature, 1 + self.K1 * curvature / 2)

        #处理发布
        flt_msg = Float64()
        flt_msg.data = flt
        self.flt_handle.publish(flt_msg)
        frt_msg = Float64()
        frt_msg.data = frt
        self.frt_handle.publish(frt_msg)

        lsa_msg = Float64()
        lsa_msg.data = left_steering_angle
        self.left_steering_handle.publish(lsa_msg)
        rsa_msg = Float64()
        rsa_msg.data = right_steering_angle
        self.right_steering_handle.publish(rsa_msg)

        if self.rl_v is not None:
            self.rlv_pub.publish(Float64(data=self.rl_v))
        if self.rr_v is not None:
            self.rrv_pub.publish(Float64(data=self.rr_v))
    def main_loop(self):
        self.differential_simulator()


def main(args=None):
    rclpy.init(args=args)
    node = AchermannSimulatorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        print('Shutting down')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
if __name__ == '__main__':
    main()
