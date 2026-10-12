import rclpy

from geometry_msgs.msg import Twist
from sensor_msgs.msg import Joy

def joy_callback(msg, publisher):
    # Create a Twist message from the Joy message.
    twist_msg = Twist()
    
    # 왼쪽 스틱 세로축(axes[1]): 전진 / 후진 (선속도)
    twist_msg.linear.x = 0.5 * msg.axes[1]  
    
    # 오른쪽 스틱 가로축(axes[3] 또는 axes[0]): 좌 / 우 회전 (각속도)
    # *참고: 사용하는 게임패드 종류에 따라 오른쪽 스틱의 가로축 인덱스가 다를 수 있습니다. (보통 XBox/F710 등은 axes[3] 사용)
    twist_msg.angular.z = 0.5 * msg.axes[3]  

    # Publish the Twist message to the /cmd_vel topic.
    publisher.publish(twist_msg)

def main():
    rclpy.init()

    # Create a node that subscribes to the /joy topic and publishes to the /cmd_vel topic.
    node = rclpy.create_node('joy_controller')
    
    # 퍼블리셔를 먼저 생성해야 람다 함수 내부에서 참조할 수 있습니다.
    publisher = node.create_publisher(Twist, '/cmd_vel', 10)
    subscription = node.create_subscription(
        Joy, 
        '/joy', 
        lambda msg: joy_callback(msg, publisher), 
        10
    )

    # Spin the node to receive messages and call the joy_callback function for each message.
    rclpy.spin(node)

    # Clean up before exiting.
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()