#include <rclcpp/rclcpp.hpp>
#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/solvers.h>
#include <moveit/task_constructor/stages.h>

namespace mtc = moveit::task_constructor;

class SimpleGraspNode : public rclcpp::Node {
public:
  SimpleGraspNode(const rclcpp::NodeOptions& options) : Node("simple_grasp_node", options) {
    RCLCPP_INFO(get_logger(), "Simple Grasp Node started");
  }

  void run() {
    mtc::Task task;
    task.stages()->setName("grasp_test");
    task.loadRobotModel(shared_from_this());

    auto gripper_group = get_parameter_or<std::string>("gripper_group_name", "gripper");
    auto open_pose = get_parameter_or<std::string>("gripper_open_pose", "open");
    auto close_pose = get_parameter_or<std::string>("gripper_close_pose", "close");

    auto interpol = std::make_shared<mtc::solvers::JointInterpolationPlanner>();

    // Current state
    auto current = std::make_unique<mtc::stages::CurrentState>("current");
    task.add(std::move(current));

    // Open gripper
    auto open = std::make_unique<mtc::stages::MoveTo>("open gripper", interpol);
    open->setGroup(gripper_group);
    open->setGoal(open_pose);
    task.add(std::move(open));

    // Close gripper
    auto close = std::make_unique<mtc::stages::MoveTo>("close gripper", interpol);
    close->setGroup(gripper_group);
    close->setGoal(close_pose);
    task.add(std::move(close));

    try {
      task.init();
    } catch (const std::exception& e) {
      RCLCPP_ERROR(get_logger(), "Init failed: %s", e.what());
      return;
    }

    if (!task.plan(5)) {
      RCLCPP_ERROR(get_logger(), "Planning failed");
      return;
    }
    RCLCPP_INFO(get_logger(), "Planning succeeded");
    task.introspection().publishSolution(*task.solutions().front());

    if (get_parameter_or<bool>("execute", false)) {
      auto result = task.execute(*task.solutions().front());
      if (result.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
        RCLCPP_ERROR(get_logger(), "Execution failed");
      else
        RCLCPP_INFO(get_logger(), "Execution succeeded");
    }
  }
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);
  auto node = std::make_shared<SimpleGraspNode>(options);
  node->run();
  rclcpp::shutdown();
  return 0;
}