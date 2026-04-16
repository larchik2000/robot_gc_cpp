#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import os

class CameraDisplay(Node):
    def __init__(self):
        super().__init__('camera_display')
        
        # Проверяем GUI переменную
        self.gui = os.getenv('GUI', 'true').lower() in ['true', '1', 'yes']
        
        # Подписка на топик камеры (измените на ваш топик)
        sub_image_topic_name = "/rgb"  # Или ваш топик из Isaac Sim
        self.camera_subscriber = self.create_subscription(
            Image, 
            sub_image_topic_name, 
            self.camera_cb, 
            10
        )
        
        self.bridge = CvBridge()
        self.get_logger().info(f"Camera Display Node started. GUI: {self.gui}")
    
    def camera_cb(self, msg):
        try:
            # Конвертируем ROS Image в OpenCV
            frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            
            # Отображаем если GUI включен
            if self.gui:
                cv2.imshow("Robot Camera View", frame)
                cv2.waitKey(1)
        except Exception as e:
            self.get_logger().error(f"Error processing image: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = CameraDisplay()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
