# 纯固态面阵激光雷达ROS2驱动包

创建工作空间：
```
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws
git clone https://gitee.com/shenzhen-smart-people/ws_30pcd_et3_ros2.git
```

编译代码：
```
cd ~/ros2_ws
colcon build --packages-select ws_30pcd_et3_ros2
```

代码启动方式一：
通过RVIZ显示：
```
cd ~/ros2_ws
source install/setup.bash
ros2 run ws_30pcd_et3_ros2 main_node
ros2 run rviz2 rviz2
```
点击RVIZ的左上角File->Open Config->加载ws_30pcd_et3_ros2/launch/points_imu.rviz

代码启动方式二：
启动launch：
```
cd ~/ros2_ws
ros2 launch  ws_30pcd_et3_ros2 scan_frame.launch.py
```