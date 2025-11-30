import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

class VelocityPublisher(Node):
    def __init__(self):
        super().__init__('vel_publisher_node')
        
        # 创建发布者
        # 话题名称: 'cmd_vel'
        # 消息类型: Twist
        # 队列长度: 10
        self.publisher_ = self.create_publisher(Twist, 'cmd_vel', 10)
        
        # 设置定时器，0.1秒执行一次 timer_callback (即 10Hz)
        timer_period = 0.1  
        self.timer = self.create_timer(timer_period, self.timer_callback)
        
        self.get_logger().info('发布者节点已启动，准备发送速度指令...')

    def timer_callback(self):
        # 创建 Twist 消息对象
        msg = Twist()
        
        msg.linear.x = 1.0
        msg.linear.y = 2.0
        msg.angular.z = 3.0
        
        # 发布消息
        self.publisher_.publish(msg)
        
        # 在终端打印日志，方便调试
        self.get_logger().info(f'发布消息 -> linear_vel_x: {msg.linear.x:.2f}, linear_vel_y: {msg.linear.y:.2f}, angle_vel_z: {msg.angular.z:.2f}')

def main(args=None):
    rclpy.init(args=args) # 初始化 ROS 2 客户端库
    node = VelocityPublisher() # 创建节点对象
    
    try:
        rclpy.spin(node) # 保持节点运行，检测回调
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node() # 销毁节点
        rclpy.shutdown()    # 关闭 ROS 2

if __name__ == '__main__':
    main()