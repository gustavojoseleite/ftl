// Converte o fix GNSS em posição da base no referencial comum, para o UKF.
//
//   gnss/fix + imu/data + TF base_footprint -> gnss_link  ->  odometry/gps  (+ set_pose)
//   ftl/state_filter (saída do UKF)                       ->  ftl/state, depois da partida
//
// Antena: a posição da base é a da antena menos o braço de alavanca (TF do veículo), girado pela
// atitude completa da IMU. Covariância: a do fix, se houver; senão gnss_sigma_h e gnss_sigma_v.
// Fixes inválidos são descartados. Partida: enquanto o UKF estiver a mais de reset_distance do
// GNSS, cada fix válido também vai para set_pose. O ftl/state só é repassado depois que o UKF
// chegou perto do GNSS, e saltos acima de max_speed são descartados (StepGate).
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <utility>

#include "ftl_localization/gnss_math.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace ftl_localization
{

class GnssOdometry : public rclcpp::Node
{
public:
  explicit GnssOdometry(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("gnss_odometry", options),
    local_(declare_parameter("datum_lat", -20.9494), declare_parameter("datum_lon", -48.4794)),
    gate_(declare_parameter("max_speed", 20.0),
      static_cast<int>(declare_parameter("max_drops", 10)))
  {
    sigma_h_ = declare_parameter("gnss_sigma_h", 0.02);
    sigma_v_ = declare_parameter("gnss_sigma_v", 0.04);
    reset_distance_ = declare_parameter("reset_distance", 3.0);
    world_ = declare_parameter("world_frame", std::string("ftl_map"));
    base_ = declare_parameter("base_frame", std::string("base_footprint"));
    gnss_ = declare_parameter("gnss_frame", std::string("gnss_link"));

    buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    listener_ = std::make_unique<tf2_ros::TransformListener>(*buffer_, this, false);
    odometry_ = create_publisher<nav_msgs::msg::Odometry>("odometry/gps", 10);
    reset_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("set_pose", 10);
    output_ = create_publisher<nav_msgs::msg::Odometry>("ftl/state", 20);
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "imu/data", 20, [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {on_imu(*m);});
    state_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "ftl/state_filter", 20, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {on_state(m);});
    fix_sub_ = create_subscription<sensor_msgs::msg::NavSatFix>(
      "gnss/fix", 10, [this](sensor_msgs::msg::NavSatFix::ConstSharedPtr m) {on_fix(*m);});
    timer_ = rclcpp::create_timer(
      this, get_clock(), std::chrono::milliseconds(500), [this]() {lookup_lever();});
  }

private:
  void lookup_lever()
  {
    if (lever_) {
      return;
    }
    try {
      const auto t = buffer_->lookupTransform(base_, gnss_, tf2::TimePointZero).transform;
      lever_ = Vec3{t.translation.x, t.translation.y, t.translation.z};
    } catch (const tf2::TransformException &) {
      return;
    }
    RCLCPP_INFO(
      get_logger(), "GNSS antenna at (%.3f, %.3f, %.3f) m", lever_->x, lever_->y, lever_->z);
  }

  void on_imu(const sensor_msgs::msg::Imu & msg)
  {
    const auto & q = msg.orientation;
    attitude_ = Quaternion{q.x, q.y, q.z, q.w};
    yaw_ = yaw_from_quaternion(*attitude_);
  }

  void on_state(const nav_msgs::msg::Odometry::ConstSharedPtr & msg)
  {
    const auto & p = msg->pose.pose.position;
    const double t = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
    if (!ready_) {
      state_ = std::make_pair(p.x, p.y);
      return;
    }
    if (gate_.accept(t, p.x, p.y)) {
      state_ = std::make_pair(p.x, p.y);
      output_->publish(*msg);
    }
  }

  void on_fix(const sensor_msgs::msg::NavSatFix & msg)
  {
    if (!valid_fix(msg.status.status, msg.latitude, msg.longitude) || !yaw_ || !lever_) {
      return;
    }
    const auto xy = base_position(
      local_.to_enu(msg.latitude, msg.longitude), *attitude_, *lever_);
    const Variances v = horizontal_variances(
      msg.position_covariance, msg.position_covariance_type, sigma_h_, sigma_v_);
    nav_msgs::msg::Odometry out;
    out.header.stamp = msg.header.stamp;
    out.header.frame_id = world_;
    out.child_frame_id = base_;
    out.pose.pose.position.x = xy.first;
    out.pose.pose.position.y = xy.second;
    out.pose.pose.orientation.w = 1.0;
    out.pose.covariance[0] = v.east;
    out.pose.covariance[7] = v.north;
    out.pose.covariance[14] = v.up;
    for (int i : {21, 28, 35}) {
      out.pose.covariance[i] = 1e6;  // a orientação não vem do GNSS
    }
    odometry_->publish(out);
    if (far(xy.first, xy.second)) {
      reset(msg, xy.first, xy.second, v.east, v.north);
    } else if (!ready_) {
      ready_ = true;
      RCLCPP_INFO(get_logger(), "filter on the GNSS, publishing ftl/state");
    }
  }

  bool far(double x, double y) const
  {
    if (!state_ || !std::isfinite(state_->first) || !std::isfinite(state_->second)) {
      return true;
    }
    return std::hypot(state_->first - x, state_->second - y) > reset_distance_;
  }

  void reset(
    const sensor_msgs::msg::NavSatFix & msg, double x, double y, double var_e, double var_n)
  {
    geometry_msgs::msg::PoseWithCovarianceStamped pose;
    pose.header.stamp = msg.header.stamp;
    pose.header.frame_id = world_;
    pose.pose.pose.position.x = x;
    pose.pose.pose.position.y = y;
    pose.pose.pose.orientation.z = std::sin(*yaw_ / 2.0);
    pose.pose.pose.orientation.w = std::cos(*yaw_ / 2.0);
    pose.pose.covariance[0] = var_e;
    pose.pose.covariance[7] = var_n;
    pose.pose.covariance[14] = 1e-4;
    pose.pose.covariance[21] = 1e-4;
    pose.pose.covariance[28] = 1e-4;
    pose.pose.covariance[35] = 1e-3;
    reset_pub_->publish(pose);
    gate_.clear();
    RCLCPP_INFO(get_logger(), "filter reset to (%.2f, %.2f) m", x, y);
  }

  LocalFrame local_;
  StepGate gate_;
  double sigma_h_{0.02}, sigma_v_{0.04}, reset_distance_{3.0};
  std::string world_, base_, gnss_;
  std::optional<double> yaw_;
  std::optional<Quaternion> attitude_;
  std::optional<std::pair<double, double>> state_;
  std::optional<Vec3> lever_;
  bool ready_{false};
  std::unique_ptr<tf2_ros::Buffer> buffer_;
  std::unique_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_, output_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr reset_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr state_sub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr fix_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace ftl_localization

RCLCPP_COMPONENTS_REGISTER_NODE(ftl_localization::GnssOdometry)
