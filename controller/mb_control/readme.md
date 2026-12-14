sudo ip link set can0 up type can bitrate 500000
ros2 bag record /ee/path /hand/pose /obstacle/pose /robot/pose /robot_collision_markers
ros2 launch natnet_ros2 natnet_ros2.launch.py serverIP:=192.168.1.15 clientIP:=192.168.1.4 serverType:=unicast pub_rigid_body:=true pub_rigid_body_marker:=true pub_pointcloud:=true