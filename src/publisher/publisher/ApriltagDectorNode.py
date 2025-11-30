import cv2
import apriltag
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

class ApriltagPIDController(Node):
    def __init__(self):
        super().__init__('apriltag_pid_controller')
        data = np.load('src/publisher/publisher/camera_calibration.npz')
        p_param = 0.05
        i_param = 0.0
        d_param = 0.001

        self.declare_parameter('camera_matrix', data['mtx'].flatten().tolist())
        self.declare_parameter('dist_coeffs', data['dist'].flatten().tolist())
        self.declare_parameter('tag_size', 0.046)  # 标签大小，单位：米
        self.declare_parameter('camera_id', 2)
        self.declare_parameter('kp_x', p_param)
        self.declare_parameter('ki_x', i_param)
        self.declare_parameter('kd_x', d_param)
        self.declare_parameter('kp_y', p_param)
        self.declare_parameter('ki_y', i_param)
        self.declare_parameter('kd_y', d_param)
        self.declare_parameter('max_vel', 0.3)  # 最大速度限制

        # 获取参数
        cam_mat = self.get_parameter('camera_matrix').value
        self.camera_matrix = np.array(cam_mat).reshape(3, 3)
        self.dist_coeffs = np.array(self.get_parameter('dist_coeffs').value)
        self.tag_size = self.get_parameter('tag_size').value
        self.camera_id = self.get_parameter('camera_id').value

        # PID参数
        self.kp_x = self.get_parameter('kp_x').value
        self.ki_x = self.get_parameter('ki_x').value
        self.kd_x = self.get_parameter('kd_x').value
        self.kp_y = self.get_parameter('kp_y').value
        self.ki_y = self.get_parameter('ki_y').value
        self.kd_y = self.get_parameter('kd_y').value
        self.max_vel = self.get_parameter('max_vel').value

        # 初始化PID变量
        self.error_x = 0.0
        self.error_y = 0.0
        self.integral_x = 0.0
        self.integral_y = 0.0
        self.prev_error_x = 0.0
        self.prev_error_y = 0.0

        # 初始化检测器和摄像头
        options = apriltag.DetectorOptions(families="tag36h11")
        self.detector = apriltag.Detector(options)
        self.cap = cv2.VideoCapture(self.camera_id)
        if not self.cap.isOpened():
            self.get_logger().error("Failed to open camera")
            # 无法打开摄像头
            raise RuntimeError("Failed to open camera")
            # 无法打开摄像头

        # 创建发布者
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)

        # 创建定时器来控制处理频率
        self.timer = self.create_timer(0.03, self.process_frame)  # 约30Hz

        self.get_logger().info("Apriltag PID控制器已启动")

    def process_frame(self):
        ret, frame = self.cap.read()
        if not ret:
            self.get_logger().error("Failed to grab frame")
            # 抓取帧失败
            return

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        results = self.detector.detect(gray)

        if results:
            # 仅处理第一个检测到的标签
            r = results[0]
            (ptA, ptB, ptC, ptD) = r.corners
            pts = [tuple(map(int, pt)) for pt in [ptA, ptB, ptC, ptD]]

            # 绘制标签边界
            for i in range(4):
                cv2.line(frame, pts[i], pts[(i+1)%4], (0, 255, 0), 2)
            (cX, cY) = (int(r.center[0]), int(r.center[1]))
            cv2.circle(frame, (cX, cY), 5, (0, 0, 255), -1)

            # 计算3D姿态
            obj_points = np.array([
                [-self.tag_size/2, -self.tag_size/2, 0],
                [self.tag_size/2, -self.tag_size/2, 0],
                [self.tag_size/2, self.tag_size/2, 0],
                [-self.tag_size/2, self.tag_size/2, 0]
            ], dtype=np.float32)
            img_points = r.corners.astype(np.float32)

            success, rvec, tvec = cv2.solvePnP(
                obj_points, img_points,
                self.camera_matrix, self.dist_coeffs
            )

            if success:
                # 获取XY方向偏移量（单位：米）
                self.error_x = tvec[0][0]  # X方向偏移量
                self.error_y = tvec[1][0]  # Y方向偏移量

                # 计算PID控制输出
                self.calculate_pid()

                # 发布速度命令
                self.publish_velocity()

                # 在帧上显示信息
                cv2.putText(frame, f"X Offset: {self.error_x:.3f}m",
                            (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 0, 0), 2)
                cv2.putText(frame, f"Y Offset: {self.error_y:.3f}m",
                            (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 0, 0), 2)
        else:
            self.get_logger().warn("No tag detected")

        # 显示图像
        cv2.imshow("AprilTag Tracking", frame)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            self.destroy_node()
            rclpy.shutdown()

    def calculate_pid(self):
        # 计算积分项（带有积分钳位以防止饱和）
        self.integral_x += self.error_x
        self.integral_y += self.error_y
        self.integral_x = np.clip(self.integral_x, -1.0, 1.0)
        self.integral_y = np.clip(self.integral_y, -1.0, 1.0)

        # 计算微分项
        derivative_x = self.error_x - self.prev_error_x
        derivative_y = self.error_y - self.prev_error_y

        # 计算PID输出
        output_x = self.kp_x * self.error_x + self.ki_x * self.integral_x + self.kd_x * derivative_x
        output_y = self.kp_y * self.error_y + self.ki_y * self.integral_y + self.kd_y * derivative_y

        # 速度限制
        self.vel_x = np.clip(output_x, -self.max_vel, self.max_vel)
        self.vel_y = np.clip(output_y, -self.max_vel, self.max_vel)

        # 将当前误差保存为下一次迭代的上一次误差
        self.prev_error_x = self.error_x
        self.prev_error_y = self.error_y

    def publish_velocity(self):
        twist = Twist()
        twist.linear.x = -self.vel_x  
        twist.linear.y = -self.vel_y
        twist.linear.z = 0.0
        twist.angular.x = 0.0
        twist.angular.y = 0.0
        twist.angular.z = 0.0

        self.cmd_pub.publish(twist)
        self.get_logger().info(f"Publishing velocity command: X={twist.linear.x:.3f}, Y={twist.linear.y:.3f}")

    def destroy_node(self):
        self.cap.release()
        cv2.destroyAllWindows()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = ApriltagPIDController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()