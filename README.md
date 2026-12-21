# 差速混合Ackermann驱动模拟器和控制逻辑
尺寸参数在config.env和/src/sim_pkg/worlds/car.sdf.xacro,修改参数需要同步修改
## 运行
### 构建
```bash
colcon build --symlink-install
```
### 终端1
```bash
#启动模拟器和桥接器节点
source install/setup.bash
ros2 launch sim_pkg sim.launch.py
```
### 终端2
```bash
#启动控制器,阿卡曼模拟器和键盘控制
source install/setup.bash
ros2 launch driver_pkg driver.launch.py acc:=1.0
```
键盘窗口中，按住 W/S 发送正/负加速度，I/K 每次调整 0.1 m/s²。
松开、同时按住 W 和 S 或按空格时清零驱动扭矩，车辆滑行。
A/D 转向，O/L 调整转弯半径，1/2/3 切换四驱、前驱和后驱。
加速度通过 `/car/target_acc` 下发，实际加速度受路面和车辆动力学影响。

## 结构
模拟器和桥接器在`sim_pkg`
`driver_pkg`里面的AckermannSim管:
  模拟前轮单电机差速驱动双轮
    提供角度分配,扭矩分配和速度模拟
# 生成式人工智能使用声明:
使用ChatGPT调试错误,生成测试文件,生成键盘控制器节点
不使用AI生成模拟器配置,桥接器,差速驱动模拟器和主控制器逻辑
