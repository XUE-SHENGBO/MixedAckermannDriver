from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
import rclpy

from std_msgs.msg import Float64
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from std_msgs.msg import String
from rclpy.qos import qos_profile_default
from rclpy.qos import DurabilityPolicy, QoSProfile

import os 
import numpy as np

from driver_pkg.steering import SteeringGeometry

ALPHA = 0.9#PID内置一阶低通滤波器常数

FRONT_SHARE = {'front': 1.0, 'four': 0.5, 'rear': 0.0}


class PIDController:
    def __init__(self,P,I,D,target):
        self.P = P
        self.I = I
        self.D = D
        self.target = target
        self.addup_abs_limit = 1000
        self.output_abs_limit = 2000.0
        self.reset()

    def calc(self, measure, timestamp):
        if measure is None:
            return 0.0

        error = self.target - measure
        self.p_part = self.P * error
        if self.last_time is None:
            # 首个有效样本只计算比例项，并建立时间和测量基准。
            self.last_time = timestamp
            self.last_measure = measure
            self.control = self.p_part
            return self.control

        self.dt = (timestamp - self.last_time).nanoseconds / 1e9
        self.addup += error * self.dt
        self.addup = np.clip(self.addup,-self.addup_abs_limit,self.addup_abs_limit)
        self.i_part = self.I * self.addup

        # 对测量值微分，避免目标突变引起微分冲击。
        rate = (measure - self.last_measure) / self.dt
        if self.derivative is None:
            self.derivative = rate
        else:
            self.derivative = ALPHA * rate + (1 - ALPHA) * self.derivative
        self.d_part = -self.D * self.derivative

        self.last_time = timestamp
        self.last_measure = measure
        self.control = self.p_part + self.i_part + self.d_part
        self.control = np.clip(self.control,-self.output_abs_limit,self.output_abs_limit)
        return self.control

    def reset(self):
        self.p_part = self.i_part = self.d_part = 0.0
        self.control = 0.0
        self.addup = 0.0
        self.last_measure = None
        self.derivative = None
        self.last_time = None
        self.dt = None

class MainControllerNode(Node):
    def __init__(self):
        super().__init__('Main_Controller_Node')

        self.geometry = SteeringGeometry.from_config()
        self.K1 = self.geometry.pivot_track
        self.K2 = float(os.getenv('K2'))
        self.L = self.geometry.wheelbase
        self.I = float(os.getenv('I'))
        self.M = float(os.getenv('TOT_M'))
        self.COM = float(os.getenv("COM"))
        self.BODY_MASS = float(os.getenv("BODY_MASS"))
        self.WHEEL_MASS = float(os.getenv('WHEEL_MASS'))
        self.FRONT_WHEEL_TORQUE_LIMIT = float(os.getenv("FRONT_WHEEL_TORQUE_LIMIT"))


        self.wheel_r = float(os.getenv('WHEEL_R'))
        self.target_acc = 0.0
        self.target_radius = float('inf')

        #接受目标加速度和转向命令
        self.create_subscription(Float64,'/car/turning_radius',self.radius_input,qos_profile_default)
        self.create_subscription(Float64,'/car/target_acc',self.acc_input,qos_profile_default)

        #接受状态切换
        self.create_subscription(String,'/car/mode',self.mode_receiver,qos_profile_default)
        self.mode = 'four'
        # 保留最近一次生效的模式，供后启动的键盘窗口读取。
        self.mode_status = self.create_publisher(
            String, '/car/current_mode',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.mode_status.publish(String(data=self.mode))

        #接受四轮速度
        self.create_subscription(JointState,"/car/joint_state",self.joint_analyzer,qos_profile_default)
        self.wheel_speed = {}
        self.rl_v = None
        self.rr_v = None
        self.sim_f_v = None
        self.create_subscription(Float64,'/car/sim_front_velocity',self.sim_front_v_receiver,qos_profile_default)
        
        #创建前轮模拟扭矩发布器
        self.front_torque_handle = self.create_publisher(Float64,'/car/sim_front_torque',qos_profile_default)

        #创建后轮扭矩发布器
        self.rear_left_torque_handle = self.create_publisher(Float64,"/car/rear_left_wheel_torque",qos_profile_default)
        self.rear_right_torque_handle = self.create_publisher(Float64,"/car/rear_right_wheel_torque",qos_profile_default)
        
        #创建差速锁发布器
        self.differential_locker_handle = self.create_publisher(Bool,"/car/sim_differential_locked",qos_profile_default)#未使用

        #创建主循环
        self.create_timer(0.05,self.main_loop)

    def mode_receiver(self,msg):
        if msg.data not in FRONT_SHARE:
            self.get_logger().warning(f'忽略未知驱动模式 {msg.data!r}')
            return
        if self.mode != msg.data:
            self.mode = msg.data
            self.mode_status.publish(String(data=self.mode))

    def radius_input(self,msg):
        radius = self.geometry.clamp_radius(msg.data)
        if radius is not None:
            self.target_radius = radius

    def acc_input(self,msg):
        self.target_acc = msg.data

    def joint_analyzer(self,msg: JointState):#获取后轮角速度
        self.wheel_speed.update(zip(msg.name, msg.velocity))
        self.rl_v = self.wheel_speed.get('rear_left_wheel_joint')
        self.rr_v = self.wheel_speed.get('rear_right_wheel_joint')

    def sim_front_v_receiver(self,msg):
        self.sim_f_v = msg.data

    def torque_analyzer(self):
        """返回前桥、左后轮和右后轮的加速度前馈扭矩 (N·m)。"""
        front_share = FRONT_SHARE[self.mode]#读取前桥驱动力占比

        # 将所有力臂除以转弯半径的绝对值。直行时曲率为零，各比值均为 1。
        curvature = abs(1.0 / self.target_radius)#曲率
        half_track = self.K1 * curvature / 2
        lateral = self.L * curvature
        # 前轮等扭矩，内外轮相对转向轴的偏移 ±K3 在平均力臂中抵消。
        front_ratio = (np.hypot(1 - half_track, lateral)
                       + np.hypot(1 + half_track, lateral)) / 2
        # 后轮等分驱动力，两个力臂中的 ±K2/2 相互抵消。
        rear_ratio = 1.0
        com_ratio = np.hypot(1.0, (self.COM + self.L / 2) * curvature)
        lever = front_share * front_ratio + (1 - front_share) * rear_ratio
        force = (self.M * com_ratio + self.I * curvature**2 / com_ratio) * self.target_acc / lever#计算总驱动力
        torque = force * self.wheel_r #计算总扭力

        rear = (1 - front_share) * torque / 2
        return front_share * torque, rear, rear

    def torque_stacker(self):
        tot_force = self.M * self.target_acc
        tot_torque = tot_force * self.wheel_r

        limit = self.FRONT_WHEEL_TORQUE_LIMIT * 0.75
        front_torque = np.clip(tot_torque, -limit, limit)

        tot_rear_torque = tot_torque - front_torque

        curvature = 1.0 / self.target_radius
        offset = self.K2 * curvature / 2

        rear_left_torque = tot_rear_torque * (1 - offset) / 2
        rear_right_torque = tot_rear_torque * (1 + offset) / 2
        
        return front_torque,rear_left_torque,rear_right_torque
    def main_loop(self):
        # 加速度模式直接输出前馈扭矩，松键时不使用零速 PID 制动。
        #front, left, right = self.torque_analyzer()
        front,left,right = self.torque_stacker()

        self.front_torque_handle.publish(Float64(data=float(front)))
        self.rear_left_torque_handle.publish(Float64(data=float(left)))
        self.rear_right_torque_handle.publish(Float64(data=float(right)))


def main(args=None):
    rclpy.init(args=args)
    node = MainControllerNode()
    
    try:
        rclpy.spin(node=node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
