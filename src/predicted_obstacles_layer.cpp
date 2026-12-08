#include "tb3_predictive_nav/predicted_obstacles_layer.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "pluginlib/class_list_macros.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

namespace tb3_predictive_nav
{

void PredictedObstaclesLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("PredictedObstaclesLayer: failed to lock lifecycle node");
  }

  declareParameter("enabled", rclcpp::ParameterValue(true));
  declareParameter("topic", rclcpp::ParameterValue(std::string("/predicted_obstacles/points")));
  declareParameter("point_expiry_sec", rclcpp::ParameterValue(0.5));
  declareParameter("extra_padding_m", rclcpp::ParameterValue(0.12));
  declareParameter("skirt_width_m", rclcpp::ParameterValue(0.08));
  declareParameter("robot_clear_radius_m", rclcpp::ParameterValue(0.15));
  declareParameter("max_cost", rclcpp::ParameterValue(253));

  node->get_parameter(name_ + ".enabled", enabled_);
  node->get_parameter(name_ + ".topic", topic_);
  node->get_parameter(name_ + ".point_expiry_sec", point_expiry_sec_);
  node->get_parameter(name_ + ".extra_padding_m", extra_padding_m_);
  node->get_parameter(name_ + ".skirt_width_m", skirt_width_m_);
  node->get_parameter(name_ + ".robot_clear_radius_m", robot_clear_radius_m_);
  node->get_parameter(name_ + ".max_cost", max_cost_);
  max_cost_ = std::clamp(max_cost_, 1, 253);

  last_msg_time_ = node->now();
  current_ = true;

  sub_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
    topic_,
    rclcpp::QoS(10),
    std::bind(&PredictedObstaclesLayer::cloudCallback, this, std::placeholders::_1));

  RCLCPP_INFO(
    node->get_logger(),
    "PredictedObstaclesLayer initialized | topic=%s | expiry=%.2fs | padding=%.2fm | skirt=%.2fm | max_cost=%d",
    topic_.c_str(), point_expiry_sec_, extra_padding_m_, skirt_width_m_, max_cost_);
}

void PredictedObstaclesLayer::reset()
{
  std::lock_guard<std::mutex> lock(mutex_);
  points_.clear();
  has_msg_ = false;
  has_prev_bounds_ = false;
  current_ = true;
}

void PredictedObstaclesLayer::cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  auto node = node_.lock();
  if (!node) {
    return;
  }

  std::vector<PredictedPoint> parsed;
  const size_t n_pts = static_cast<size_t>(msg->width) * static_cast<size_t>(msg->height);
  parsed.reserve(n_pts);

  bool has_intensity = false;
  for (const auto & f : msg->fields) {
    if (f.name == "intensity") {
      has_intensity = true;
      break;
    }
  }

  // Transform predicted points into this costmap's global frame (e.g. odom or map) if needed
  double tf_tx = 0.0;
  double tf_ty = 0.0;
  double tf_c = 1.0;
  double tf_s = 0.0;
  const std::string target_frame = layered_costmap_->getGlobalFrameID();
  if (!msg->header.frame_id.empty() && msg->header.frame_id != target_frame && tf_ != nullptr) {
    try {
      const auto tf_st = tf_->lookupTransform(
        target_frame, msg->header.frame_id, tf2::TimePointZero);
      tf_tx = tf_st.transform.translation.x;
      tf_ty = tf_st.transform.translation.y;
      const auto & q = tf_st.transform.rotation;
      const double yaw = std::atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z));
      tf_c = std::cos(yaw);
      tf_s = std::sin(yaw);
    } catch (const tf2::TransformException &) {
      return;
    }
  }

  if (n_pts > 0) {
    sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iter_z(*msg, "z");

    if (has_intensity) {
      sensor_msgs::PointCloud2ConstIterator<float> iter_i(*msg, "intensity");
      for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z, ++iter_i) {
        if (!std::isfinite(*iter_x) || !std::isfinite(*iter_y)) {
          continue;
        }
        const double sx = static_cast<double>(*iter_x);
        const double sy = static_cast<double>(*iter_y);
        PredictedPoint pt;
        pt.x = tf_tx + sx * tf_c - sy * tf_s;
        pt.y = tf_ty + sx * tf_s + sy * tf_c;
        pt.radius = (std::isfinite(*iter_z) && *iter_z > 0.01f) ? static_cast<double>(*iter_z) : 0.08;
        const float raw_c = std::isfinite(*iter_i) ? *iter_i : 200.0f;
        pt.cost = static_cast<unsigned char>(
          std::clamp(raw_c, 0.0f, static_cast<float>(max_cost_)));
        parsed.push_back(pt);
      }
    } else {
      for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
        if (!std::isfinite(*iter_x) || !std::isfinite(*iter_y)) {
          continue;
        }
        const double sx = static_cast<double>(*iter_x);
        const double sy = static_cast<double>(*iter_y);
        PredictedPoint pt;
        pt.x = tf_tx + sx * tf_c - sy * tf_s;
        pt.y = tf_ty + sx * tf_s + sy * tf_c;
        pt.radius = (std::isfinite(*iter_z) && *iter_z > 0.01f) ? static_cast<double>(*iter_z) : 0.08;
        pt.cost = static_cast<unsigned char>(std::min(210, max_cost_));
        parsed.push_back(pt);
      }
    }
  }

  std::lock_guard<std::mutex> lock(mutex_);
  points_.swap(parsed);
  last_msg_time_ = node->now();
  has_msg_ = true;
}

void PredictedObstaclesLayer::updateBounds(
  double robot_x, double robot_y, double /*robot_yaw*/,
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  if (!enabled_) {
    return;
  }

  auto node = node_.lock();
  if (!node) {
    return;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  robot_x_ = robot_x;
  robot_y_ = robot_y;

  // Automatically expire stale predicted points so ghost obstacles vanish well within 1 s
  if (has_msg_) {
    const double age = (node->now() - last_msg_time_).seconds();
    if (age > point_expiry_sec_ || age < -0.5) {
      points_.clear();
      has_msg_ = false;
    }
  }

  // Always include previous frame's bounds so expired points get redrawn/cleared by base layers
  if (has_prev_bounds_) {
    *min_x = std::min(*min_x, prev_min_x_);
    *min_y = std::min(*min_y, prev_min_y_);
    *max_x = std::max(*max_x, prev_max_x_);
    *max_y = std::max(*max_y, prev_max_y_);
  }

  if (points_.empty()) {
    has_prev_bounds_ = false;
    return;
  }

  double cur_min_x = std::numeric_limits<double>::max();
  double cur_min_y = std::numeric_limits<double>::max();
  double cur_max_x = std::numeric_limits<double>::lowest();
  double cur_max_y = std::numeric_limits<double>::lowest();

  for (const auto & pt : points_) {
    const double outer_r = pt.radius + extra_padding_m_ + skirt_width_m_;
    cur_min_x = std::min(cur_min_x, pt.x - outer_r);
    cur_min_y = std::min(cur_min_y, pt.y - outer_r);
    cur_max_x = std::max(cur_max_x, pt.x + outer_r);
    cur_max_y = std::max(cur_max_y, pt.y + outer_r);
  }

  *min_x = std::min(*min_x, cur_min_x);
  *min_y = std::min(*min_y, cur_min_y);
  *max_x = std::max(*max_x, cur_max_x);
  *max_y = std::max(*max_y, cur_max_y);

  prev_min_x_ = cur_min_x;
  prev_min_y_ = cur_min_y;
  prev_max_x_ = cur_max_x;
  prev_max_y_ = cur_max_y;
  has_prev_bounds_ = true;
}

void PredictedObstaclesLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid,
  int min_i, int min_j, int max_i, int max_j)
{
  if (!enabled_) {
    return;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  if (points_.empty()) {
    return;
  }

  const double res = master_grid.getResolution();
  const double robot_clear_sq = robot_clear_radius_m_ * robot_clear_radius_m_;

  for (const auto & pt : points_) {
    const double core_r = pt.radius + extra_padding_m_;
    const double outer_r = core_r + skirt_width_m_;
    const int cell_r = static_cast<int>(std::ceil(outer_r / res));

    unsigned int cx = 0;
    unsigned int cy = 0;
    if (!master_grid.worldToMap(pt.x, pt.y, cx, cy)) {
      continue;
    }

    const int i0 = std::max(min_i, static_cast<int>(cx) - cell_r);
    const int i1 = std::min(max_i, static_cast<int>(cx) + cell_r + 1);
    const int j0 = std::max(min_j, static_cast<int>(cy) - cell_r);
    const int j1 = std::min(max_j, static_cast<int>(cy) + cell_r + 1);

    for (int j = j0; j < j1; ++j) {
      for (int i = i0; i < i1; ++i) {
        double wx = 0.0;
        double wy = 0.0;
        master_grid.mapToWorld(static_cast<unsigned int>(i), static_cast<unsigned int>(j), wx, wy);

        // Keep robot's immediate footprint clear so predictions never trap the robot
        const double drx = wx - robot_x_;
        const double dry = wy - robot_y_;
        if ((drx * drx + dry * dry) < robot_clear_sq) {
          continue;
        }

        const double dist = std::hypot(wx - pt.x, wy - pt.y);
        if (dist > outer_r) {
          continue;
        }

        unsigned char cell_cost = pt.cost;
        if (dist > core_r && skirt_width_m_ > 1e-4) {
          const double alpha = 1.0 - (dist - core_r) / skirt_width_m_;
          cell_cost = static_cast<unsigned char>(std::round(static_cast<double>(pt.cost) * alpha));
        }

        const unsigned char existing = master_grid.getCost(
          static_cast<unsigned int>(i), static_cast<unsigned int>(j));
        if (existing == nav2_costmap_2d::NO_INFORMATION || existing >= nav2_costmap_2d::LETHAL_OBSTACLE) {
          continue;
        }
        if (cell_cost > existing) {
          master_grid.setCost(static_cast<unsigned int>(i), static_cast<unsigned int>(j), cell_cost);
        }
      }
    }
  }
}

}  // namespace tb3_predictive_nav

PLUGINLIB_EXPORT_CLASS(tb3_predictive_nav::PredictedObstaclesLayer, nav2_costmap_2d::Layer)
