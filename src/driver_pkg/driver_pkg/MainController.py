from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
import rclpy

from std_msgs.msg import Float64
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from std_msgs.msg import String
from rclpy.qos import qos_profile_default
from rclpy.qos import qos_profile_sensor_data

import os 
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from dotenv import load_dotenv
import numpy as np
ALPHA = 0.9#PID内置一阶低通滤波器常数
class PIDController:
    def __init__(self,P,I,D,target):
        self.P = P
        self.I = I
        self.D = D
        self.p_part = 0
        self.i_part = 0
        self.d_part = 0

        self.target = target
        self.addup = 0
        self.addup_upper_limit = 1000
        self.addup_lower_limit = -1000


        self.last_measure = None
        self.derivative = None
        self.last_time = None
        self.dt = None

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
        self.addup = min(self.addup_upper_limit, self.addup)
        self.addup = max(self.addup_lower_limit,self.addup)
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
        return self.control


class MainControllerNode(Node):
    def __init__(self):
        super().__init__('Main_Controller_Node')

        #加载环境变量
        env_path = Path(__file__).resolve().parents[2]/'config.env'
        if not env_path.exists():
            env_path = Path(get_package_share_directory('driver_pkg')) / 'config.env'
        load_dotenv(env_path)
        self.K1 = float(os.getenv('K1'))
        self.K2 = float(os.getenv('K2'))
        self.L = float(os.getenv('L'))

        self.wheel_r = float(os.getenv('WHEEL_R'))
        self.target_speed = 0.0
        self.target_radius = float('inf')

        #接受目标速度和转向命令
        self.create_subscription(Float64,'/car/turning_radius',self.radius_input,qos_profile_default)
        self.create_subscription(Float64,'/car/target_speed',self.speed_input,qos_profile_default)

        #接受状态切换
        self.create_subscription(String,'/car/mode',self.mode_receiver,qos_profile_default)
        self.mode = "four" #four四驱 front前驱 rear后驱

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

        #创建控制器
        self.front_v_target = 0
        self.rear_left_v_target = 0
        self.rear_right_v_target = 0
        self.front_sim_motor_controller = PIDController(10,1,2,target=self.front_v_target)
        self.rear_left_motor_controller = PIDController(10,1,2,target=self.rear_left_v_target)
        self.rear_right_motor_controller = PIDController(10,1,2,target=self.rear_right_v_target)

    def mode_receiver(self,msg):
        self.mode = msg.data

    def radius_input(self,msg):
        self.target_radius = msg.data
    def speed_input(self,msg):
        self.target_speed = msg.data

    def joint_analyzer(self,msg: JointState):
        self.wheel_speed.update(zip(msg.name, msg.velocity))
        self.rl_v = self.wheel_speed.get('rear_left_wheel_joint')
        self.rr_v = self.wheel_speed.get('rear_right_wheel_joint')

    def sim_front_v_receiver(self,msg):
        self.sim_f_v = msg.data

    def speed_target_analyzer(self):

        # 后轴中心线速度 (m/s) 转为各轮角速度 (rad/s)，无穷半径对应直行。
        curvature = 1.0 / self.target_radius
        omega = self.target_speed / self.wheel_r
        self.rear_left_v_target = omega * (1 - self.K2 * curvature / 2)
        self.rear_right_v_target = omega * (1 + self.K2 * curvature / 2)
        lateral = self.L * curvature
        left = np.hypot(1 - self.K1 * curvature / 2, lateral)
        right = np.hypot(1 + self.K1 * curvature / 2, lateral)
        self.front_v_target = omega * (left + right) / 2

    def main_loop(self):
        self.speed_target_analyzer()
        
        self.front_sim_motor_controller.target = self.front_v_target
        self.rear_left_motor_controller.target = self.rear_left_v_target
        self.rear_right_motor_controller.target = self.rear_right_v_target

        now = self.get_clock().now()
        sim_ft = self.front_sim_motor_controller.calc(self.sim_f_v,timestamp=now)
        rlt = self.rear_left_motor_controller.calc(self.rl_v,timestamp=now)
        rrt = self.rear_right_motor_controller.calc(self.rr_v,timestamp=now)

        sim_ft_msg = Float64()
        sim_ft_msg.data = sim_ft
        self.front_torque_handle.publish(sim_ft_msg)
        rlt_msg = Float64()
        rlt_msg.data = rlt
        self.rear_left_torque_handle.publish(rlt_msg)
        rrt_msg = Float64()
        rrt_msg.data = rrt
        self.rear_right_torque_handle.publish(rrt_msg)

    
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
