#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose, PoseStamped
import tf2_ros
from rclpy.action import ActionClient
from control_msgs.action import GripperCommand
from pymoveit2 import MoveIt2

class GraspPlanner(Node):
    def __init__(self):
        super().__init__('grasp_planner')
        
        # TF2
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # --- Параметры вашего робота ---
        joint_names = [
            "link_joint1", "link_joint2", "link_joint3",
            "link_joint4", "link_joint5"
        ]

        # Инициализация MoveIt2
        self.moveit2 = MoveIt2(
            node=self,
            joint_names=joint_names,
            base_link_name="base_link",
            end_effector_name="link_5",
            group_name="arm",
            execute_via_moveit=False,
            use_move_group_action=False
        )
        self.moveit2.max_velocity = 0.5
        self.moveit2.max_acceleration = 0.5

        # Gripper action client
        self.gripper_client = ActionClient(
            self,
            GripperCommand,
            '/gripper_controller/gripper_cmd'
        )

        # Параметры захвата
        self.grasp_height_offset = 0.07   # высота подхода над кубиком
        self.lift_height = 0.15           # высота подъёма после захвата

        self.get_logger().info("✅ Grasp Planner Node (pymoveit2) initialized")

    # ------------------------------------------------------------
    def get_cube_pose_in_base_link(self):
        """Получает текущую позицию кубика из TF (фрейм 'Cube')"""
        try:
            # Используем последнюю доступную трансформацию
            transform = self.tf_buffer.lookup_transform(
                'base_link',
                'Cube',
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.5)
            )

            pose = Pose()
            pose.position.x = transform.transform.translation.x
            pose.position.y = transform.transform.translation.y
            pose.position.z = transform.transform.translation.z
            pose.orientation = transform.transform.rotation

            self.get_logger().info(
                f"📦 Cube position: x={pose.position.x:.3f}, "
                f"y={pose.position.y:.3f}, z={pose.position.z:.3f}"
            )
            return pose

        except Exception as e:
            self.get_logger().error(f"TF lookup failed: {e}")
            return None

    # ------------------------------------------------------------
    def open_gripper(self):
        """Открывает схват (позиция 0.363)"""
        if not self.gripper_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().warn("Gripper action server not available")
            return False

        goal = GripperCommand.Goal()
        goal.command.position = 0.363
        goal.command.max_effort = 10.0
        self.gripper_client.send_goal_async(goal)
        self.get_logger().info("🔓 Gripper opened")
        return True

    # ------------------------------------------------------------
    def close_gripper(self):
        """Закрывает схват (позиция 0.0)"""
        if not self.gripper_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().warn("Gripper action server not available")
            return False

        goal = GripperCommand.Goal()
        goal.command.position = 0.0
        goal.command.max_effort = 50.0
        self.gripper_client.send_goal_async(goal)
        self.get_logger().info("🔒 Gripper closed")
        return True

    # ------------------------------------------------------------
    def plan_to_pose(self, target_pose, description="target"):
        """Планирует и выполняет движение к целевой позе"""
        pose_stamped = PoseStamped()
        pose_stamped.header.frame_id = "base_link"
        pose_stamped.header.stamp = self.get_clock().now().to_msg()
        pose_stamped.pose = target_pose

        self.moveit2.set_pose_goal(pose_stamped)

        self.get_logger().info(f"🎯 Planning to {description}...")
        if self.moveit2.plan():
            self.get_logger().info(f"✅ Plan successful for {description}")
            self.moveit2.execute()
            # Даём время на выполнение
            rclpy.spin_once(self, timeout_sec=2.0)
            return True
        else:
            self.get_logger().error(f"❌ Planning failed for {description}")
            return False

    # ------------------------------------------------------------
    def execute_grasp(self):
        """Выполняет полную последовательность: открыть схват → подход → захват → подъём"""
        self.get_logger().info("=" * 50)
        self.get_logger().info("🤖 Starting grasp sequence")
        self.get_logger().info("=" * 50)

        # 1. Получить позицию кубика
        cube_pose = self.get_cube_pose_in_base_link()
        if cube_pose is None:
            self.get_logger().error("Cannot get cube pose, aborting")
            return False

        # 2. Открыть схват
        self.open_gripper()
        rclpy.spin_once(self, timeout_sec=0.5)

        # 3. Подход к точке НАД кубиком (pre‑grasp)
        pre_grasp_pose = Pose()
        pre_grasp_pose.position.x = cube_pose.position.x
        pre_grasp_pose.position.y = cube_pose.position.y
        pre_grasp_pose.position.z = cube_pose.position.z + self.grasp_height_offset
        pre_grasp_pose.orientation = cube_pose.orientation

        if not self.plan_to_pose(pre_grasp_pose, "pre‑grasp (above cube)"):
            return False

        # 4. Опускание к кубику
        if not self.plan_to_pose(cube_pose, "grasp (at cube)"):
            return False

        # 5. Закрыть схват (захват)
        self.close_gripper()
        rclpy.spin_once(self, timeout_sec=1.0)

        # 6. Подъём с кубиком
        lift_pose = Pose()
        lift_pose.position.x = cube_pose.position.x
        lift_pose.position.y = cube_pose.position.y
        lift_pose.position.z = cube_pose.position.z + self.lift_height
        lift_pose.orientation = cube_pose.orientation

        self.plan_to_pose(lift_pose, "lift (after grasp)")

        self.get_logger().info("=" * 50)
        self.get_logger().info("🎉 GRASP SEQUENCE COMPLETED SUCCESSFULLY!")
        self.get_logger().info("=" * 50)
        return True

# ------------------------------------------------------------
def main(args=None):
    rclpy.init(args=args)
    node = GraspPlanner()

    # Небольшая задержка для инициализации TF
    rclpy.spin_once(node, timeout_sec=2.0)

    # Выполнить захват
    node.execute_grasp()

    # Оставить ноду активной (например, для повторного захвата)
    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()