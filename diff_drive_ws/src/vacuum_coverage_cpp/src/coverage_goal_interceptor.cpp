#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nav2_msgs/action/follow_path.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <fields2cover.h>

#include <memory>
#include <vector>
#include <cmath>

class CoverageGoalInterceptor : public rclcpp::Node
{
public:
  using FollowPath = nav2_msgs::action::FollowPath;
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandleFollowPath = rclcpp_action::ClientGoalHandle<FollowPath>;

  CoverageGoalInterceptor() : Node("coverage_goal_interceptor"), is_covering_(false)
  {
    // Declare parameters
    this->declare_parameter("zone_width", 3.0);
    this->declare_parameter("zone_height", 3.0);
    this->declare_parameter("robot_width", 0.35);
    this->declare_parameter("robot_min_turn_radius", 0.4);

    // Subscribers and Publishers
    goal_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/goal_pose", 10, std::bind(&CoverageGoalInterceptor::goalPoseCallback, this, std::placeholders::_1));

    path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/coverage_path", 10);

    // Action Clients
    action_client_ = rclcpp_action::create_client<FollowPath>(this, "/follow_path");
    nav_to_pose_client_ = rclcpp_action::create_client<NavigateToPose>(this, "/navigate_to_pose");

    RCLCPP_INFO(this->get_logger(), "Coverage Goal Interceptor started. Waiting for 2D Goal Pose...");
  }

private:
  void goalPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    if (is_covering_) {
      RCLCPP_WARN(this->get_logger(), "Already executing a coverage task. Ignoring new goal.");
      return;
    }

    double zone_width = this->get_parameter("zone_width").as_double();
    double zone_height = this->get_parameter("zone_height").as_double();
    double robot_width = this->get_parameter("robot_width").as_double();
    double min_turn_radius = this->get_parameter("robot_min_turn_radius").as_double();

    double cx = msg->pose.position.x;
    double cy = msg->pose.position.y;

    RCLCPP_INFO(this->get_logger(), "Received goal pose at (%.2f, %.2f). Generating coverage path...", cx, cy);

    // Cancel any straight-line NavigateToPose goals that RViz/Nav2 might have just started
    if (nav_to_pose_client_->wait_for_action_server(std::chrono::milliseconds(500))) {
      RCLCPP_INFO(this->get_logger(), "Cancelling RViz straight-line NavigateToPose goals...");
      nav_to_pose_client_->async_cancel_all_goals();
    }

    // a. Compute rectangular polygon centered on goal pose
    double half_w = zone_width / 2.0;
    double half_h = zone_height / 2.0;

    f2c::types::LinearRing ring;
    ring.addPoint(cx - half_w, cy - half_h);
    ring.addPoint(cx + half_w, cy - half_h);
    ring.addPoint(cx + half_w, cy + half_h);
    ring.addPoint(cx - half_w, cy + half_h);
    ring.addPoint(cx - half_w, cy - half_h); // Close the ring

    // b. Use Fields2Cover objects
    f2c::types::Robot robot(robot_width, robot_width);
    robot.setMinTurningRadius(min_turn_radius);

    f2c::types::Cells cells;
    f2c::types::Cell poly(ring);
    cells.addGeometry(poly);

    // Swath generation
    f2c::sg::BruteForce sg;
    auto swaths = sg.generateSwaths(0.0, robot.getCovWidth(), cells.getGeometry(0));
    RCLCPP_INFO(this->get_logger(), "Generated %zu swaths.", swaths.size());

    // Route planning
    f2c::rp::BoustrophedonOrder rp;
    auto route = rp.genSortedSwaths(swaths);
    RCLCPP_INFO(this->get_logger(), "Route planned.");

    // Path planning
    f2c::pp::DubinsCurves dubins;
    f2c::types::Path f2c_path = f2c::pp::PathPlanning::planPath(robot, route, dubins);
    RCLCPP_INFO(this->get_logger(), "Path generated with %zu states.", f2c_path.size());

    if (f2c_path.size() == 0) {
      RCLCPP_ERROR(this->get_logger(), "Generated path is empty!");
      return;
    }

    // c. Convert to nav_msgs::msg::Path
    nav_msgs::msg::Path ros_path;
    ros_path.header.frame_id = "map";
    ros_path.header.stamp = this->get_clock()->now();

    for (size_t i = 0; i < f2c_path.size(); ++i) {
      auto state = f2c_path.getState(i);
      geometry_msgs::msg::PoseStamped pose;
      pose.header.frame_id = "map";
      pose.header.stamp = this->get_clock()->now();
      pose.pose.position.x = state.point.getX();
      pose.pose.position.y = state.point.getY();
      pose.pose.position.z = 0.0;

      // Yaw to quaternion
      double yaw = state.angle;
      pose.pose.orientation.z = std::sin(yaw / 2.0);
      pose.pose.orientation.w = std::cos(yaw / 2.0);
      pose.pose.orientation.x = 0.0;
      pose.pose.orientation.y = 0.0;

      ros_path.poses.push_back(pose);
    }

    // d. Publish to /coverage_path
    path_pub_->publish(ros_path);
    RCLCPP_INFO(this->get_logger(), "Published coverage path to RViz.");

    // e. Send to Nav2 FollowPath
    sendFollowPathGoal(ros_path);
  }

  void sendFollowPathGoal(const nav_msgs::msg::Path& path)
  {
    if (!action_client_->wait_for_action_server(std::chrono::seconds(5))) {
      RCLCPP_ERROR(this->get_logger(), "FollowPath action server not available!");
      return;
    }

    auto goal_msg = FollowPath::Goal();
    goal_msg.path = path;
    goal_msg.controller_id = "FollowPath"; // Default DWB controller ID

    RCLCPP_INFO(this->get_logger(), "Sending continuous path to Nav2 FollowPath...");
    is_covering_ = true;

    auto send_goal_options = rclcpp_action::Client<FollowPath>::SendGoalOptions();
    
    send_goal_options.goal_response_callback =
      std::bind(&CoverageGoalInterceptor::goalResponseCallback, this, std::placeholders::_1);
      
    send_goal_options.feedback_callback =
      std::bind(&CoverageGoalInterceptor::feedbackCallback, this, std::placeholders::_1, std::placeholders::_2);
      
    send_goal_options.result_callback =
      std::bind(&CoverageGoalInterceptor::resultCallback, this, std::placeholders::_1);

    action_client_->async_send_goal(goal_msg, send_goal_options);
  }

  void goalResponseCallback(const GoalHandleFollowPath::SharedPtr & goal_handle)
  {
    if (!goal_handle) {
      RCLCPP_ERROR(this->get_logger(), "Goal was rejected by server");
      is_covering_ = false;
    } else {
      RCLCPP_INFO(this->get_logger(), "Goal accepted by server, executing...");
    }
  }

  void feedbackCallback(
    GoalHandleFollowPath::SharedPtr,
    const std::shared_ptr<const FollowPath::Feedback> feedback)
  {
    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
                         "Following path, distance to goal: %.2fm", 
                         feedback->distance_to_goal);
  }

  void resultCallback(const GoalHandleFollowPath::WrappedResult & result)
  {
    is_covering_ = false;
    switch (result.code) {
      case rclcpp_action::ResultCode::SUCCEEDED:
        RCLCPP_INFO(this->get_logger(), "COVERAGE COMPLETE");
        break;
      case rclcpp_action::ResultCode::ABORTED:
        RCLCPP_ERROR(this->get_logger(), "COVERAGE FAILED (Aborted)");
        break;
      case rclcpp_action::ResultCode::CANCELED:
        RCLCPP_ERROR(this->get_logger(), "COVERAGE FAILED (Canceled)");
        break;
      default:
        RCLCPP_ERROR(this->get_logger(), "COVERAGE FAILED (Unknown result code)");
        break;
    }
  }

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp_action::Client<FollowPath>::SharedPtr action_client_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_to_pose_client_;
  bool is_covering_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<CoverageGoalInterceptor>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
