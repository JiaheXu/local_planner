#pragma once
#include "local_planner/planar_mpc.hpp"
#include "local_planner/pose_mpc.hpp"
#include "local_planner/cloud_path_mpc.hpp"
#include "local_planner/msg/mpc_request.hpp"
#include "local_planner/msg/mpc_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"

namespace local_planner {
// Stateless requests carry goal epochs and previous *accepted* commands.
// This node proposes commands only; the coordinator gates ROS dispatch and
// XPolicy retains final hardware ownership and command validation.
class MpcRos {
 public:
  explicit MpcRos(const rclcpp::Node::SharedPtr& node) : node_(node) {
    frame_=node_->declare_parameter<std::string>("vehicleFrame", "astribot_viz_chassis");
    rcl_interfaces::msg::ParameterDescriptor startup_only;
    startup_only.read_only=true;
    const double chassis_radius=node_->declare_parameter<double>("chassis_clearance_m",kCloudMpcClearanceM,startup_only);
    const double obstacle_radius=node_->declare_parameter<double>("lidar_obstacle_radius_m",0.,startup_only);
    if (!(chassis_radius>0. && obstacle_radius>=0. && chassis_radius+obstacle_radius<=4.))
      throw std::invalid_argument("invalid chassis or LiDAR obstacle radius");
    const double clearance=chassis_radius+obstacle_radius;
    ObstacleCost cost;
    cost.margin=node_->declare_parameter<double>("route_obstacle_margin_m",cost.margin,startup_only);
    cost.weight=node_->declare_parameter<double>("route_obstacle_cost_weight",cost.weight,startup_only);
    const auto steps=node_->declare_parameter<int64_t>("mpc_prediction_steps",20,startup_only);
    GoalTolerance defaults;
    const auto position=node_->declare_parameter<double>("goal_position_tolerance_m",defaults.position,startup_only);
    const auto yaw=node_->declare_parameter<double>("goal_yaw_tolerance_rad",defaults.yaw,startup_only);
    cloud_pose_solver_.reset(new CloudPoseMpc(.04,clearance,cost,steps,{position,yaw}));
    RCLCPP_INFO(node_->get_logger(), "Pose MPC horizon: %d steps at 0.1 s (%.1f s)",
                static_cast<int>(steps), .1*steps);
    result_=node_->create_publisher<msg::MpcResult>("/mpc_result", 1);
    request_=node_->create_subscription<msg::MpcRequest>("/mpc_request", 1,
      [this](msg::MpcRequest::ConstSharedPtr request) { receive(*request); });
    RCLCPP_INFO(node_->get_logger(), "Cloud MPC chassis radius %.4f m + LiDAR obstacle radius %.4f m = clearance %.4f m (direct pose MPC)",
                chassis_radius,obstacle_radius,clearance);
  }
 private:
  void receive(const msg::MpcRequest& request) {
    const auto started=std::chrono::steady_clock::now();
    msg::MpcResult response;
    response.header=request.header; response.epoch=request.epoch;
    const int64_t stamp=rclcpp::Time(request.header.stamp).nanoseconds();
    const double age=(node_->now()-rclcpp::Time(request.sent_at)).seconds();
    RCLCPP_INFO(node_->get_logger(),
                "MPC timing request_id=%lld entry_age_ms=%.2f obstacles=%zu",
                static_cast<long long>(stamp), 1000.*age, request.obstacles.size());
    if (request.header.frame_id!=frame_ || stamp<=last_stamp_ || !request.epoch
        || !std::isfinite(age) || age<-.05 || age>.15 || request.obstacles.size()>500000
        || request.goal.z!=0. || request.previous_velocity.z!=0.) {
      solver_.reset(); response.error="invalid, duplicate or expired MPC request";
      result_->publish(response); return;
    }
    last_stamp_=stamp;
    if (epoch_!=request.epoch) { solver_.reset(); epoch_=request.epoch; }
    if(request.plan_yaw) {
      Points points;points.reserve(request.obstacles.size());
      for(const auto& p:request.obstacles) {
        if(p.z!=0. || !std::isfinite(p.x) || !std::isfinite(p.y)) {
          response.error="invalid planar cloud obstacle";result_->publish(response);return;
        }
        points.emplace_back(p.x,p.y);
      }
      auto solved=cloud_pose_solver_->solve({request.goal.x,request.goal.y},request.goal_yaw,points,
                                    {request.previous_velocity.x,request.previous_velocity.y},request.previous_yaw_rate,
                                    started,request.follow_waypoint_route);
      response.success=solved.success;response.blocked=solved.blocked;response.error=solved.error;response.solve_ms=solved.solve_ms;
      response.command.linear.x=solved.velocity.x();response.command.linear.y=solved.velocity.y();
      response.command.angular.z=solved.yaw_rate;response.path.header=request.header;
      for(const auto& p:solved.poses) {
        geometry_msgs::msg::PoseStamped pose;pose.header=request.header;
        pose.pose.position.x=p.x();pose.pose.position.y=p.y();
        pose.pose.orientation.z=std::sin(p.z()/2.);pose.pose.orientation.w=std::cos(p.z()/2.);
        response.path.poses.push_back(pose);
      }
      if(!response.success||response.blocked) RCLCPP_WARN(node_->get_logger(),
                  "MPC result request_id=%lld mode=pose success=%s blocked=%s solve_ms=%.3f poses=%zu command=(%.5f,%.5f,%.5f) reason=%s",
                  static_cast<long long>(stamp),response.success?"true":"false",
                  response.blocked?"true":"false",response.solve_ms,response.path.poses.size(),
                  response.command.linear.x,response.command.linear.y,response.command.angular.z,
                  response.error.empty()?"none":response.error.c_str());
      result_->publish(response);return;
    }
    Points points;
    points.reserve(request.obstacles.size());
    for (const auto& p : request.obstacles) {
      if (p.z!=0.) { response.error="non-planar obstacle"; solver_.reset(); result_->publish(response); return; }
      points.emplace_back(p.x,p.y);
    }
    auto solved=solver_.solve({request.goal.x,request.goal.y}, points,
                             {request.previous_velocity.x,request.previous_velocity.y});
    response.success=solved.success; response.blocked=solved.blocked;
    response.error=solved.error; response.solve_ms=solved.solve_ms;
    response.command.linear.x=solved.velocity.x(); response.command.linear.y=solved.velocity.y();
    response.path.header=request.header;
    for (const auto& xy : solved.path) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header=request.header; pose.pose.orientation.w=1.;
      pose.pose.position.x=xy.x(); pose.pose.position.y=xy.y();
      response.path.poses.push_back(pose);
    }
    if(!response.success||response.blocked) RCLCPP_WARN(node_->get_logger(),
                "MPC result request_id=%lld mode=xy success=%s blocked=%s solve_ms=%.3f poses=%zu command=(%.5f,%.5f,%.5f) reason=%s",
                static_cast<long long>(stamp),response.success?"true":"false",
                response.blocked?"true":"false",response.solve_ms,response.path.poses.size(),
                response.command.linear.x,response.command.linear.y,response.command.angular.z,
                response.error.empty()?"none":response.error.c_str());
    result_->publish(response);
  }
  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<msg::MpcRequest>::SharedPtr request_;
  rclcpp::Publisher<msg::MpcResult>::SharedPtr result_;
  PlanarMpc solver_;
  std::unique_ptr<CloudPoseMpc> cloud_pose_solver_;
  std::string frame_;
  uint64_t epoch_=0;
  int64_t last_stamp_=0;
};
}  // namespace local_planner
