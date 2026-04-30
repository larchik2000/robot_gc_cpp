#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from sensor_msgs.msg import Image, PointCloud2, PointField
from std_msgs.msg import Header
from cv_bridge import CvBridge
import cv2
import numpy as np
import struct

class StereoDepthNode(Node):
    def __init__(self):
        super().__init__('stereo_depth_node')
        
        # Параметры камер (оптимизированные для красного кубика)
        self.declare_parameter('baseline', 0.2)
        self.declare_parameter('focal_length', 1108.7)
        self.declare_parameter('num_disparities', 128)  # увеличено для лучшей точности
        self.declare_parameter('block_size', 9)  # уменьшено для лучшей детализации
        self.declare_parameter('show_debug', True)  # показывать отладочные окна
        
        self.baseline = self.get_parameter('baseline').value
        self.focal_length = self.get_parameter('focal_length').value
        self.num_disparities = self.get_parameter('num_disparities').value
        self.block_size = self.get_parameter('block_size').value
        self.show_debug = self.get_parameter('show_debug').value
        
        # QoS для реального времени
        qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        self.bridge = CvBridge()
        self.left_img = None
        self.right_img = None
        self.timestamp = None
        
        # Подписки на топики камер
        self.sub_left = self.create_subscription(
            Image, 
            '/stereo_camera/left/rgb', 
            self.left_callback, 
            qos
        )
        self.sub_right = self.create_subscription(
            Image, 
            '/stereo_camera/right/rgb', 
            self.right_callback, 
            qos
        )
        
        # Публикация
        self.pub_disparity = self.create_publisher(Image, '/stereo/disparity', 10)
        self.pub_depth = self.create_publisher(Image, '/stereo/depth', 10)
        self.pub_pointcloud = self.create_publisher(PointCloud2, '/stereo/pointcloud', 10)
        
        # Настройка стерео матчера с улучшенными параметрами
        self.stereo = cv2.StereoSGBM_create(
            minDisparity=0,
            numDisparities=self.num_disparities,
            blockSize=self.block_size,
            P1=8 * 3 * self.block_size**2,
            P2=32 * 3 * self.block_size**2,
            disp12MaxDiff=1,
            uniquenessRatio=5,  # уменьшено для лучшего сопоставления
            speckleWindowSize=50,  # уменьшено
            speckleRange=16,  # уменьшено
            preFilterCap=63,  # добавлен предварительный фильтр
            mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY  # улучшенный режим
        )
        
        # Альтернативный матчер (BM) для сравнения
        self.stereo_bm = cv2.StereoBM_create(
            numDisparities=self.num_disparities,
            blockSize=self.block_size
        )
        
        # Таймер для публикации (30 FPS)
        self.create_timer(0.033, self.process_stereo)
        
        # Счетчик кадров для отладки
        self.frame_count = 0
        
        self.get_logger().info(f'Stereo Depth Node started!')
        self.get_logger().info(f'  Baseline: {self.baseline}m')
        self.get_logger().info(f'  Focal length: {self.focal_length}px')
        self.get_logger().info(f'  Num disparities: {self.num_disparities}')
        self.get_logger().info(f'  Block size: {self.block_size}')
    
    def left_callback(self, msg):
        self.left_img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        self.timestamp = msg.header.stamp
    
    def right_callback(self, msg):
        self.right_img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
    
    def process_stereo(self):
        if self.left_img is None or self.right_img is None:
            return
        
        self.frame_count += 1
        
        # Конвертируем в оттенки серого
        left_gray = cv2.cvtColor(self.left_img, cv2.COLOR_BGR2GRAY)
        right_gray = cv2.cvtColor(self.right_img, cv2.COLOR_BGR2GRAY)
        
        # Улучшаем контраст для лучшего сопоставления
        left_gray = cv2.equalizeHist(left_gray)
        right_gray = cv2.equalizeHist(right_gray)
        
        # Вычисляем диспарантность (пробуем оба алгоритма)
        disparity_sgbm = self.stereo.compute(left_gray, right_gray).astype(np.float32) / 16.0
        disparity_bm = self.stereo_bm.compute(left_gray, right_gray).astype(np.float32) / 16.0
        
        # Используем SGBM как основной (он точнее)
        disparity = disparity_sgbm
        
        # Очищаем шум
        disparity = self.clean_disparity(disparity)
        
        # Публикуем карту диспарантности
        disparity_norm = cv2.normalize(disparity, None, 0, 255, cv2.NORM_MINMAX).astype(np.uint8)
        disparity_msg = self.bridge.cv2_to_imgmsg(disparity_norm, 'mono8')
        disparity_msg.header.stamp = self.timestamp
        disparity_msg.header.frame_id = 'left_camera_frame'
        self.pub_disparity.publish(disparity_msg)
        
        # Вычисляем глубину (в метрах)
        with np.errstate(divide='ignore', invalid='ignore'):
            depth = np.zeros_like(disparity)
            mask = disparity > 0
            depth[mask] = (self.focal_length * self.baseline) / disparity[mask]
            depth[~mask] = 0.0
        
        # Ограничиваем максимальную глубину
        depth[depth > 5.0] = 0.0
        
        # Публикуем карту глубины
        depth_norm = cv2.normalize(depth, None, 0, 255, cv2.NORM_MINMAX).astype(np.uint8)
        depth_msg = self.bridge.cv2_to_imgmsg(depth_norm, 'mono8')
        depth_msg.header.stamp = self.timestamp
        depth_msg.header.frame_id = 'left_camera_frame'
        self.pub_depth.publish(depth_msg)
        
        # Создаем облако точек
        self.publish_pointcloud(disparity, self.left_img)
        
        # Отладочная информация
        non_zero = disparity[disparity > 0]
        if len(non_zero) > 0 and self.frame_count % 30 == 0:
            self.get_logger().info(
                f'Disparity - min: {non_zero.min():.2f}, '
                f'max: {non_zero.max():.2f}, '
                f'mean: {non_zero.mean():.2f}, '
                f'non-zero: {len(non_zero)} px'
            )
        
        # Показываем отладочные окна
        if self.show_debug:
            # Показываем исходные изображения
            stereo_pair = np.hstack((left_gray, right_gray))
            cv2.imshow('Left (gray)', left_gray)
            cv2.imshow('Right (gray)', right_gray)
            cv2.imshow('Stereo Pair', stereo_pair)
            cv2.imshow('Disparity', disparity_norm)
            cv2.imshow('Depth', depth_norm)
            
            # Показываем цветную маску где есть глубина
            depth_mask = np.zeros_like(self.left_img)
            depth_mask[mask] = self.left_img[mask]
            cv2.imshow('Depth Mask', depth_mask)
            
            cv2.waitKey(1)
    
    def clean_disparity(self, disparity):
        """Очистка карты диспарантности от шума"""
        # Медианный фильтр для удаления шума
        cleaned = cv2.medianBlur(disparity.astype(np.uint8), 5).astype(np.float32)
        
        # Морфологическое закрытие для заполнения дыр
        kernel = np.ones((3, 3), np.uint8)
        cleaned = cv2.morphologyEx(cleaned, cv2.MORPH_CLOSE, kernel)
        
        return cleaned
    
    def publish_pointcloud(self, disparity, color_image):
        h, w = disparity.shape
        
        # Создаем маску валидных точек (с небольшим порогом)
        mask = disparity > 1.0  # минимальный порог диспарантности
        
        # Координаты пикселей
        u, v = np.meshgrid(np.arange(w), np.arange(h))
        
        # Вычисляем 3D координаты
        Z = np.zeros_like(disparity)
        X = np.zeros_like(disparity)
        Y = np.zeros_like(disparity)
        
        Z[mask] = (self.focal_length * self.baseline) / disparity[mask]
        X[mask] = (u[mask] - w/2) * Z[mask] / self.focal_length
        Y[mask] = (v[mask] - h/2) * Z[mask] / self.focal_length
        
        # Формируем точки для PointCloud2
        points = []
        colors = []
        
        # Сэмплируем каждые N пикселей для производительности
        step = 3  # уменьшил шаг для лучшей детализации
        for i in range(0, h, step):
            for j in range(0, w, step):
                if mask[i, j] and Z[i, j] < 3.0:  # ограничиваем дальность
                    points.append([X[i, j], Y[i, j], Z[i, j]])
                    bgr = color_image[i, j]
                    r, g, b = int(bgr[2]), int(bgr[1]), int(bgr[0])
                    colors.append([r, g, b])
        
        if len(points) < 10:
            self.get_logger().warn(f'Too few points: {len(points)}')
            return
        
        # Создаем PointCloud2
        header = Header()
        header.stamp = self.timestamp
        header.frame_id = 'left_camera_frame'
        
        fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='rgb', offset=12, datatype=PointField.UINT32, count=1),
        ]
        
        # Упаковываем данные
        pointcloud_data = []
        for pt, col in zip(points, colors):
            rgb = (col[0] << 16) | (col[1] << 8) | col[2]
            pointcloud_data.append(struct.pack('fffI', pt[0], pt[1], pt[2], rgb))
        
        msg = PointCloud2(
            header=header,
            height=1,
            width=len(points),
            fields=fields,
            is_bigendian=False,
            point_step=16,
            row_step=16 * len(points),
            data=b''.join(pointcloud_data),
            is_dense=False
        )
        
        self.pub_pointcloud.publish(msg)
        self.get_logger().debug(f'Published pointcloud with {len(points)} points')

def main(args=None):
    rclpy.init(args=args)
    node = StereoDepthNode()
    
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