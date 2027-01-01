#include <algorithm>
#include <string>
#include <memory>

#include "nav2_core/exceptions.hpp"
#include "nav2_util/node_utils.hpp"
#include "AROB_lab4/llc_controller.hpp"
#include "nav2_util/geometry_utils.hpp"

using std::hypot;
using std::min;
using std::max;
using std::abs;
using nav2_util::declare_parameter_if_not_declared;
using nav2_util::geometry_utils::euclidean_distance;

namespace p14_foa_controller
{

/**
 * Find element in iterator with the minimum calculated value
 */
template<typename Iter, typename Getter>
Iter min_by(Iter begin, Iter end, Getter getCompareVal)
{
  if (begin == end) {
    return end;
  }
  auto lowest = getCompareVal(*begin);
  Iter lowest_it = begin;
  for (Iter it = ++begin; it != end; ++it) {
    auto comp = getCompareVal(*it);
    if (comp < lowest) {
      lowest = comp;
      lowest_it = it;
    }
  }
  return lowest_it;
}

void LLCLocalPlanner::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name, const std::shared_ptr<tf2_ros::Buffer> tf,
  const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent;

  auto node = node_.lock();

  costmap_ros_ = costmap_ros;
  tf_ = tf;
  plugin_name_ = name;
  logger_ = node->get_logger();
  clock_ = node->get_clock();

  declare_parameter_if_not_declared(
    node, plugin_name_ + ".transform_tolerance", rclcpp::ParameterValue(
      0.1));
  
  
  //-------------------------FOA CONTROLLER-------------------------
  declare_parameter_if_not_declared(node, plugin_name_ + ".robot_radius", rclcpp::ParameterValue(0.22));
  declare_parameter_if_not_declared(node, plugin_name_ + ".D_gap", rclcpp::ParameterValue(0.30));
  declare_parameter_if_not_declared(node, plugin_name_ + ".D_scal", rclcpp::ParameterValue(1.0));
  declare_parameter_if_not_declared(node, plugin_name_ + ".d_c", rclcpp::ParameterValue(0.10));
  declare_parameter_if_not_declared(node, plugin_name_ + ".lookahead_dist", rclcpp::ParameterValue(0.5));
  declare_parameter_if_not_declared(node, plugin_name_ + ".k_att", rclcpp::ParameterValue(1.0));
  declare_parameter_if_not_declared(node, plugin_name_ + ".max_linear_vel", rclcpp::ParameterValue(0.22));
  declare_parameter_if_not_declared(node, plugin_name_ + ".max_angular_vel", rclcpp::ParameterValue(1.8));

  node->get_parameter(plugin_name_ + ".robot_radius", robot_radius_);
  node->get_parameter(plugin_name_ + ".D_gap", D_gap_);
  node->get_parameter(plugin_name_ + ".D_scal", D_scal_);
  node->get_parameter(plugin_name_ + ".d_c", d_c_);
  node->get_parameter(plugin_name_ + ".lookahead_dist", lookahead_dist_);
  node->get_parameter(plugin_name_ + ".k_att", k_att_);
  node->get_parameter(plugin_name_ + ".max_linear_vel", max_linear_vel_);
  node->get_parameter(plugin_name_ + ".max_angular_vel", max_angular_vel_);

  //Suscripción al sensor LiDAR
  scan_sub_ = node->create_subscription<sensor_msgs::msg::LaserScan>(
  "/scan", rclcpp::SensorDataQoS(),
  std::bind(&LLCLocalPlanner::scanCallback, this, std::placeholders::_1)); //Con std::bind cada vez que llega un mensaje, ROS2 llamará a la función scanCallback


  double transform_tolerance;
  node->get_parameter(plugin_name_ + ".transform_tolerance", transform_tolerance);
  transform_tolerance_ = rclcpp::Duration::from_seconds(transform_tolerance);

  global_pub_ = node->create_publisher<nav_msgs::msg::Path>("received_global_plan", 1);
}

//Function to read the last measurement of the laser
void LLCLocalPlanner::scanCallback(sensor_msgs::msg::LaserScan::ConstSharedPtr msg)
{
  std::lock_guard<std::mutex> lock(scan_mutex_);
  last_scan_ = msg;
}

void LLCLocalPlanner::cleanup()
{
  RCLCPP_INFO(
    logger_,
    "Cleaning up controller: %s of type llc_controller::LLCLocalPlanner",
    plugin_name_.c_str());
  global_pub_.reset();
  scan_sub_.reset();
}

void LLCLocalPlanner::activate()
{
  RCLCPP_INFO(
    logger_,
    "Activating controller: %s of type llc_controller::LLCLocalPlanner\"  %s",
    plugin_name_.c_str(),plugin_name_.c_str());
  global_pub_->on_activate();
}

void LLCLocalPlanner::deactivate()
{
  RCLCPP_INFO(
    logger_,
    "Dectivating controller: %s of type llc_controller::LLCLocalPlanner\"  %s",
    plugin_name_.c_str(),plugin_name_.c_str());
  global_pub_->on_deactivate();
}

void LLCLocalPlanner::setSpeedLimit(const double& speed_limit, const bool& percentage)
{
  (void) speed_limit;
  (void) percentage;
}

geometry_msgs::msg::TwistStamped LLCLocalPlanner::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * goal_checker)
{
  (void)velocity;
  (void)goal_checker;

  auto transformed_plan = transformGlobalPlan(pose); //Local costmap plan transformed to local frame of the robot

  // Find the first pose which is at a distance greater than the specified lookahed distance
  auto goal_pose_it = std::find_if(
    transformed_plan.poses.begin(), transformed_plan.poses.end(), [&](const auto & ps) {
      return hypot(ps.pose.position.x, ps.pose.position.y) >= lookahead_dist_;
    });

  // If the last pose is still within lookahed distance, take the last pose
  if (goal_pose_it == transformed_plan.poses.end()) {
    goal_pose_it = std::prev(transformed_plan.poses.end());
  }
  
  
  //include here your code for the low level controller
  //-------------------------FOA CONTROLLER-------------------------
  //(0) Read of laser measurements
  sensor_msgs::msg::LaserScan::ConstSharedPtr scan;
  {
    std::lock_guard<std::mutex> lock(scan_mutex_);
    scan = last_scan_;
  }
  if (!scan) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 1000, "No /scan data");
    geometry_msgs::msg::TwistStamped stop;   // velocidades a 0 por defecto
    stop.header.frame_id = pose.header.frame_id;
    stop.header.stamp = clock_->now();
    return stop;
  }

  //(1) Intermediate target within the local costmap plan at a distance lookahead_dist of current robot's pose
  auto goal_pose = goal_pose_it->pose;

  //(2) Compute desired velocity (directly go from robot position to goal_pose). vN=k(goal_pose - (dc,0))
  double vNx = k_att_*(goal_pose.position.x - d_c_);
  double vNy = k_att_*goal_pose.position.y;
  //Limit to v_max
  double vNnorm = std::hypot(vNx,vNy);
  if(vNnorm > max_linear_vel_){
    vNx = max_linear_vel_ * vNx / vNnorm;
    vNy = max_linear_vel_ * vNy / vNnorm;
  }

  //(3) Compute delta (angle between measurements of laser) and wnorm
  double delta = scan->angle_increment;
  double wnorm = D_gap_*delta/(2*D_scal_);
  
  //(4) Initialize the counters of the sum over laser points
  double sumW=0.0, rhatx=0.0, rhaty=0.0;

  //(5) Transformation from base_scan to base_link
  auto tf_robot_laser = tf_->lookupTransform(costmap_ros_->getBaseFrameID(), scan->header.frame_id, tf2::TimePointZero);
  double tx = tf_robot_laser.transform.translation.x;
  double ty = tf_robot_laser.transform.translation.y;
  double yaw = tf2::getYaw(tf_robot_laser.transform.rotation);

  //(6) Loop over all laser points
  for (size_t i = 0; i < scan->ranges.size(); ++i){
    double d = scan->ranges[i]; //Laser position in scan_frame

    if(!std::isfinite(d) || d < scan->range_min || d > scan->range_max) { //invalid ray: Hasn't impacted an obstacle
      continue;
    }

    double ang = scan->angle_min + i * scan->angle_increment + yaw;
    //Laser point position wrt d_c frame
    double px = tx + d * std::cos(ang) - d_c_;
    double py = ty + d * std::sin(ang);

    double pnorm = std::hypot(px, py);

    double Di = std::max(pnorm - robot_radius_, 0.01); 
    double rix = -px / pnorm; //If we are working in robot's (d_c,0) frame the robot is already in position (0,0)
    double riy = -py / pnorm;

    double wi = D_scal_/Di;

    sumW += wi;
    rhatx += wi*rix;
    rhaty += wi*riy;
  }

  //(7) rhat y rhatnorm
  sumW = std::min(sumW, wnorm);
  rhatx = sumW * rhatx;
  rhaty = sumW * rhaty;
  double rhatnorm = std::hypot(rhatx, rhaty);
  RCLCPP_INFO_THROTTLE(logger_, *clock_, 1000,
  "rhatnorm=%.2f  rhat=(%.2f, %.2f)  vN=(%.2f, %.2f)", rhatnorm, rhatx, rhaty, vNx, vNy);

  if(rhatnorm < 1e-6){
    geometry_msgs::msg::TwistStamped cmd_vel;
    cmd_vel.header.frame_id = pose.header.frame_id;
    cmd_vel.header.stamp = clock_->now();
    cmd_vel.twist.linear.x = vNx; //PUT HERE THE CURRENT VELOCITY OF THE PLATFORM
    cmd_vel.twist.angular.z = vNy/d_c_;

    return cmd_vel;
  }

  //(8) lambdar y lambdae
  double lambdar = rhatnorm < 2.0 ? std::cos(M_PI*rhatnorm/2.0): -1;
  lambdar = ((rhatx*vNx + rhaty*vNy)>0 && rhatnorm > 1.0) ? -lambdar: lambdar;
  double lambdae = rhatnorm < 1.0 ? 1.0 + std::sin(M_PI*rhatnorm/2.0): 2.0*std::sin(M_PI/(2.0*rhatnorm));

  //(9) Velocidad del punto adelantado calculada con Modulation matrix: psipunto = E @ D @ E.T @ vN
  double rx = rhatx / rhatnorm;
  double ry = rhaty / rhatnorm;
  double rdotvN = rx * vNx + ry * vNy;
  double edotvN = -ry * vNx + rx * vNy;
  double psipuntox = lambdar * rdotvN * rx - lambdae * edotvN * ry;
  double psipuntoy = lambdar * rdotvN * ry + lambdae * edotvN * rx;

  //(10) Transformation to linear and angular velocities
  double v = psipuntox;
  double w = psipuntoy / d_c_;
  double scale = std::max({1.0, std::abs(v) / max_linear_vel_, std::abs(w) / max_angular_vel_}); //We cannot use clamp because the robot may want to go backwards and we may change the velocity direction
  v /= scale;
  w /= scale;
  //-----------------------------------------------------------------

  // Create and publish a TwistStamped message with the desired velocity
  geometry_msgs::msg::TwistStamped cmd_vel;
  cmd_vel.header.frame_id = pose.header.frame_id;
  cmd_vel.header.stamp = clock_->now();
  cmd_vel.twist.linear.x = v; //PUT HERE THE CURRENT VELOCITY OF THE PLATFORM
  cmd_vel.twist.angular.z = w;

  return cmd_vel;
}

void LLCLocalPlanner::setPlan(const nav_msgs::msg::Path & path)
{
  global_pub_->publish(path);
  global_plan_ = path;

}

nav_msgs::msg::Path
LLCLocalPlanner::transformGlobalPlan(
  const geometry_msgs::msg::PoseStamped & pose)
{
  // Original mplementation taken fron nav2_dwb_controller

  if (global_plan_.poses.empty()) {
    throw nav2_core::PlannerException("Received plan with zero length");
  }

  // let's get the pose of the robot in the frame of the plan
  geometry_msgs::msg::PoseStamped robot_pose;
  if (!transformPose(
      tf_, global_plan_.header.frame_id, pose,
      robot_pose, transform_tolerance_))
  {
    throw nav2_core::PlannerException("Unable to transform robot pose into global plan's frame");
  }

  // We'll discard points on the plan that are outside the local costmap
  nav2_costmap_2d::Costmap2D * costmap = costmap_ros_->getCostmap();
  double dist_threshold = std::max(costmap->getSizeInCellsX(), costmap->getSizeInCellsY()) *
    costmap->getResolution() / 2.0;

  // First find the closest pose on the path to the robot
  auto transformation_begin =
    min_by(
    global_plan_.poses.begin(), global_plan_.poses.end(),
    [&robot_pose](const geometry_msgs::msg::PoseStamped & ps) {
      return euclidean_distance(robot_pose, ps);
    });

  // From the closest point, look for the first point that's further then dist_threshold from the
  // robot. These points are definitely outside of the costmap so we won't transform them.
  auto transformation_end = std::find_if(
    transformation_begin, end(global_plan_.poses),
    [&](const auto & global_plan_pose) {
      return euclidean_distance(robot_pose, global_plan_pose) > dist_threshold;
    });

  // Helper function for the transform below. Transforms a PoseStamped from global frame to local
  auto transformGlobalPoseToLocal = [&](const auto & global_plan_pose) {
      // We took a copy of the pose, let's lookup the transform at the current time
      geometry_msgs::msg::PoseStamped stamped_pose, transformed_pose;
      stamped_pose.header.frame_id = global_plan_.header.frame_id;
      stamped_pose.header.stamp = pose.header.stamp;
      stamped_pose.pose = global_plan_pose.pose;
      transformPose(
        tf_, costmap_ros_->getBaseFrameID(),
        stamped_pose, transformed_pose, transform_tolerance_);
      return transformed_pose;
    };

  // Transform the near part of the global plan into the robot's frame of reference.
  nav_msgs::msg::Path transformed_plan;
  std::transform(
    transformation_begin, transformation_end,
    std::back_inserter(transformed_plan.poses),
    transformGlobalPoseToLocal);
  transformed_plan.header.frame_id = costmap_ros_->getBaseFrameID();
  transformed_plan.header.stamp = pose.header.stamp;

  // Remove the portion of the global plan that we've already passed so we don't
  // process it on the next iteration (this is called path pruning)
  global_plan_.poses.erase(begin(global_plan_.poses), transformation_begin);
  global_pub_->publish(transformed_plan);

  if (transformed_plan.poses.empty()) {
    throw nav2_core::PlannerException("Resulting plan has 0 poses in it.");
  }

  return transformed_plan;
}

bool LLCLocalPlanner::transformPose(
  const std::shared_ptr<tf2_ros::Buffer> tf,
  const std::string frame,
  const geometry_msgs::msg::PoseStamped & in_pose,
  geometry_msgs::msg::PoseStamped & out_pose,
  const rclcpp::Duration & transform_tolerance
) const
{
  // Implementation taken as is from nav_2d_utils in nav2_dwb_controller

  if (in_pose.header.frame_id == frame) {
    out_pose = in_pose;
    return true;
  }

  try {
    tf->transform(in_pose, out_pose, frame);
    return true;
  } catch (tf2::ExtrapolationException & ex) {
    auto transform = tf->lookupTransform(
      frame,
      in_pose.header.frame_id,
      tf2::TimePointZero
    );
    if (
      (rclcpp::Time(in_pose.header.stamp) - rclcpp::Time(transform.header.stamp)) >
      transform_tolerance)
    {
      RCLCPP_ERROR(
        rclcpp::get_logger("tf_help"),
        "Transform data too old when converting from %s to %s",
        in_pose.header.frame_id.c_str(),
        frame.c_str()
      );
      RCLCPP_ERROR(
        rclcpp::get_logger("tf_help"),
        "Data time: %ds %uns, Transform time: %ds %uns",
        in_pose.header.stamp.sec,
        in_pose.header.stamp.nanosec,
        transform.header.stamp.sec,
        transform.header.stamp.nanosec
      );
      return false;
    } else {
      tf2::doTransform(in_pose, out_pose, transform);
      return true;
    }
  } catch (tf2::TransformException & ex) {
    RCLCPP_ERROR(
      rclcpp::get_logger("tf_help"),
      "Exception in transformPose: %s",
      ex.what()
    );
    return false;
  }
  return false;
}

}  // namespace p14_foa_controller

// Register this controller as a nav2_core plugin
PLUGINLIB_EXPORT_CLASS(p14_foa_controller::LLCLocalPlanner,nav2_core::Controller)
