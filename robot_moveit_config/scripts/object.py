#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from tf2_ros import TransformListener, Buffer
from geometry_msgs.msg import TransformStamped
from moveit_msgs.msg import CollisionObject, PlanningScene
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose
from visualization_msgs.msg import Marker

class TfToCollisionObject(Node):
    def __init__(self):
        super().__init__('tf_to_collision_object')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Публикация в planning scene MoveIt
        self.scene_pub = self.create_publisher(
            PlanningScene, 
            '/planning_scene', 
            10
        )
        
        # Публикация маркеров для визуализации
        self.marker_pub = self.create_publisher(
            Marker,
            '/visualization_marker',
            10
        )
        
        # Таймер
        self.timer = self.create_timer(0.5, self.publish_objects)
        
        self.get_logger().info("TF to Collision Object Node started")

    def publish_objects(self):
        planning_scene_msg = PlanningScene()
        planning_scene_msg.is_diff = True

        # 1. Куб (только визуализация, без коллизий)
        try:
            trans_cube: TransformStamped = self.tf_buffer.lookup_transform(
                'base_link',
                'Cube',
                rclpy.time.Time()
            )
            
            # Маркер для куба
            cube_marker = Marker()
            cube_marker.header.frame_id = trans_cube.header.frame_id
            cube_marker.header.stamp = self.get_clock().now().to_msg()
            cube_marker.ns = 'cube'
            cube_marker.id = 0
            cube_marker.type = Marker.CUBE
            cube_marker.action = Marker.ADD
            cube_marker.pose.position.x = trans_cube.transform.translation.x
            cube_marker.pose.position.y = trans_cube.transform.translation.y
            cube_marker.pose.position.z = trans_cube.transform.translation.z
            cube_marker.pose.orientation = trans_cube.transform.rotation
            cube_marker.scale.x = 0.04
            cube_marker.scale.y = 0.04
            cube_marker.scale.z = 0.04
            cube_marker.color.r = 1.0
            cube_marker.color.g = 0.0
            cube_marker.color.b = 0.0
            cube_marker.color.a = 0.8
            cube_marker.lifetime.sec = 1
            
            self.marker_pub.publish(cube_marker)
            self.get_logger().info(f"Cube at ({cube_marker.pose.position.x:.2f}, {cube_marker.pose.position.y:.2f}, {cube_marker.pose.position.z:.2f})")
            
        except Exception as e:
            self.get_logger().debug(f"Cube not available: {e}")

        # 2. Цилиндр (коллизия + визуализация)
        try:
            trans_cyl: TransformStamped = self.tf_buffer.lookup_transform(
                'base_link',
                'Cylinder',
                rclpy.time.Time()
            )
            
            # Визуальный маркер для цилиндра
            cyl_marker = Marker()
            cyl_marker.header.frame_id = trans_cyl.header.frame_id
            cyl_marker.header.stamp = self.get_clock().now().to_msg()
            cyl_marker.ns = 'cylinder'
            cyl_marker.id = 1
            cyl_marker.type = Marker.CYLINDER
            cyl_marker.action = Marker.ADD
            cyl_marker.pose.position.x = trans_cyl.transform.translation.x
            cyl_marker.pose.position.y = trans_cyl.transform.translation.y
            cyl_marker.pose.position.z = trans_cyl.transform.translation.z
            cyl_marker.pose.orientation = trans_cyl.transform.rotation
            # Для маркера: [радиус, радиус, высота]
            cyl_marker.scale.x = 0.1  # радиус X
            cyl_marker.scale.y = 0.1  # радиус Y
            cyl_marker.scale.z = 1.0  # высота
            cyl_marker.color.r = 0.0
            cyl_marker.color.g = 0.0
            cyl_marker.color.b = 1.0
            cyl_marker.color.a = 0.8
            cyl_marker.lifetime.sec = 1
            
            self.marker_pub.publish(cyl_marker)
            
            # Объект коллизии для цилиндра (для MoveIt)
            collision_obj = CollisionObject()
            collision_obj.header.frame_id = trans_cyl.header.frame_id
            collision_obj.header.stamp = self.get_clock().now().to_msg()
            collision_obj.id = 'Cylinder'
            collision_obj.operation = CollisionObject.ADD

            primitive = SolidPrimitive()
            primitive.type = SolidPrimitive.CYLINDER
            # Для коллизии: [высота, радиус]
            primitive.dimensions = [1.0, 0.1]
            collision_obj.primitives.append(primitive)

            pose = Pose()
            pose.position.x = trans_cyl.transform.translation.x
            pose.position.y = trans_cyl.transform.translation.y
            pose.position.z = trans_cyl.transform.translation.z
            pose.orientation = trans_cyl.transform.rotation
            collision_obj.primitive_poses.append(pose)

            planning_scene_msg.world.collision_objects.append(collision_obj)
            self.get_logger().info(f"Cylinder at ({pose.position.x:.2f}, {pose.position.y:.2f}, {pose.position.z:.2f})")
            
        except Exception as e:
            self.get_logger().debug(f"Cylinder not available: {e}")

        # Публикуем planning scene (только цилиндр как коллизия)
        if planning_scene_msg.world.collision_objects:
            self.scene_pub.publish(planning_scene_msg)

def main(args=None):
    rclpy.init(args=args)
    node = TfToCollisionObject()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()