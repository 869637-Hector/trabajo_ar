#ifndef LLC_CONTROLLER_H
#define LLC_CONTROLLER_H
#include <string>
#include <vector>
#include <memory>

#include "nav2_core/controller.hpp"
#include "rclcpp/rclcpp.hpp"
#include "pluginlib/class_loader.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.h" //To compute the yaw tolerance from get_tolerances
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "nav2_core/goal_checker.hpp" //To be able to check xy_tolerance and yaw_tolerance

//foa
#include <mutex>
#include "sensor_msgs/msg/laser_scan.hpp" //To read laser measurements

namespace p14_foa_controller
{

class LLCLocalPlanner : public nav2_core::Controller
{
public:
  LLCLocalPlanner() = default;
  ~LLCLocalPlanner() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name, const std::shared_ptr<tf2_ros::Buffer> tf,
    const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;


  void cleanup() override;
  void activate() override;
  void deactivate() override;
  void setSpeedLimit(const double & speed_limit, const bool & percentage) override;

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override;

  void setPlan(const nav_msgs::msg::Path & path) override;

protected:
  nav_msgs::msg::Path transformGlobalPlan(const geometry_msgs::msg::PoseStamped & pose);

  bool transformPose(
    const std::shared_ptr<tf2_ros::Buffer> tf,
    const std::string frame,
    const geometry_msgs::msg::PoseStamped & in_pose,
    geometry_msgs::msg::PoseStamped & out_pose,
    const rclcpp::Duration & transform_tolerance
  ) const;

  //foa
  void scanCallback(sensor_msgs::msg::LaserScan::ConstSharedPtr msg); //Read laser measurements. ROS llama a esta función cada vez que se publican medidas de laser en el topic /scan
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_; //La suscripción a /scan
  sensor_msgs::msg::LaserScan::ConstSharedPtr last_scan_; //Puntero al último mensaje de /scan recibido
  std::mutex scan_mutex_; //Callback escribe en last_scan_ y en el bucle de control leeremos last_scan_ 

  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::string plugin_name_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  rclcpp::Logger logger_ {rclcpp::get_logger("LLCLocalPlanner")};
  rclcpp::Clock::SharedPtr clock_;

  //foa variables of .yaml
	double robot_radius_; //R desde el punto adelantado
  double D_gap_; //Margen donde ||r||=1; define la región en la que el robot esta a mas de Dgap de cualquier obstaculo (desde dc estará a R+Dgap de cualquier obstáculo)
  double D_scal_; //Parámetro de los pesos
  double d_c_; //Punto adelantado del robot que se toma como centro del circulo por el que aproximamos el robot, para que este punto sí siga la trayectoria
  double lookahead_dist_; //Distancia a la cual se pone el target intermedio goal_pose
  double k_att_; //Ganancia de la vN=k(goal_pose - pos_robot)
  double max_linear_vel_, max_angular_vel_;

  //Leer la ruta y pasarla a ejes del robot
  rclcpp::Duration transform_tolerance_ {0, 0};
  nav_msgs::msg::Path global_plan_;
  std::shared_ptr<rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>> global_pub_;

  //-------------------------PID CONTROLLER-------------------------
  // PID parameters and speed limits of the robot
  double kp_, ki_, kd_;
  //double goal_tolerance_;

  // Errors and times needed to compute the actuators
  double integral_error_ {0.0};
  double prev_error_ {0.0};
  rclcpp::Time last_time_ {0, 0, RCL_ROS_TIME}; //{seconds, nanoseconds, ROS time instead of System time}
  //-----------------------------------------------------------------

};

}  // namespace p14_foa_controller

#endif  //LLC_CONTROLLER_H