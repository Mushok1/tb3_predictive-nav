#ifndef TB3_PREDICTIVE_NAV__PREDICTED_OBSTACLES_LAYER_HPP_
#define TB3_PREDICTIVE_NAV__PREDICTED_OBSTACLES_LAYER_HPP_

#include <mutex>
#include <string>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace tb3_predictive_nav
{

struct PredictedPoint
{
  double x{0.0};
  double y{0.0};
  double radius{0.08};
  unsigned char cost{200};
};

/**
 * @brief Nav2 Costmap2D layer that paints predicted future obstacle positions
 *        from a PointCloud2 (x, y, z=radius, intensity=cost) and automatically
 *        expires all points older than point_expiry_sec (default 0.5 s < 1.0 s).
 */
class PredictedObstaclesLayer : public nav2_costmap_2d::Layer
{
public:
  PredictedObstaclesLayer() = default;
  ~PredictedObstaclesLayer() override = default;

  void onInitialize() override;
  void updateBounds(
    double robot_x, double robot_y, double robot_yaw,
    double * min_x, double * min_y, double * max_x, double * max_y) override;
  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid,
    int min_i, int min_j, int max_i, int max_j) override;
  void reset() override;
  bool isClearable() override {return true;}

private:
  void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);

  std::string topic_{"/predicted_obstacles/points"};
  double point_expiry_sec_{0.5};
  double extra_padding_m_{0.12};
  double skirt_width_m_{0.08};
  double robot_clear_radius_m_{0.15};
  int max_cost_{253};

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  std::mutex mutex_;
  std::vector<PredictedPoint> points_;
  rclcpp::Time last_msg_time_{0, 0, RCL_ROS_TIME};
  bool has_msg_{false};

  double robot_x_{0.0};
  double robot_y_{0.0};
  bool has_prev_bounds_{false};
  double prev_min_x_{0.0};
  double prev_min_y_{0.0};
  double prev_max_x_{0.0};
  double prev_max_y_{0.0};
};

}  // namespace tb3_predictive_nav

#endif  // TB3_PREDICTIVE_NAV__PREDICTED_OBSTACLES_LAYER_HPP_
