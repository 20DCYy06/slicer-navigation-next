#include <cmath>
#include <map>
#include <mutex>
#include <vector>

#include <costmap_2d/obstacle_layer.h>
#include <pluginlib/class_list_macros.hpp>
#include <sensor_msgs/point_cloud2_iterator.h>

namespace slicer_navigation {

class TimedObstacleLayer final : public costmap_2d::ObstacleLayer {
 public:
  void onInitialize() override {
    costmap_2d::ObstacleLayer::onInitialize();
    ros::NodeHandle nh("~/" + name_);
    nh.param("far_obstacle_keep_s", keep_s_, 0.);
    nh.param("far_obstacle_min_range_m", near_m_, 25.);
  }

  void updateBounds(double x, double y, double yaw, double* min_x, double* min_y,
                    double* max_x, double* max_y) override {
    if (!(keep_s_ > 0.)) {
      costmap_2d::ObstacleLayer::updateBounds(x, y, yaw, min_x, min_y, max_x, max_y);
      return;
    }
    // Pin the same observations for the stock layer and the hit timestamps.
    // ObservationBuffer uses a recursive mutex. Never timestamp clearing rays.
    std::vector<costmap_2d::Observation> hits;
    {
      std::vector<std::unique_lock<costmap_2d::ObservationBuffer>> locks;
      for (auto& buffer : marking_buffers_) locks.emplace_back(*buffer);
      costmap_2d::ObstacleLayer::updateBounds(x, y, yaw, min_x, min_y, max_x, max_y);
      if (!enabled_) return;
      getMarkingObservations(hits);
    }
    // Rolling costmaps move their origin by integer cells. Store world cell
    // indices so that the age of an old hit never transfers to another cell.
    const auto ox = std::lround(getOriginX() / getResolution());
    const auto oy = std::lround(getOriginY() / getResolution());
    const auto now = ros::Time::now();
    bool fresh = false;
    for (const auto& obs : hits) {
      const auto stamp = obs.cloud_->header.stamp;
      // A valid all-no-return scan still advances sensor time. A cached
      // observation or repeated old packet must not drive expiry.
      if (!stamp.isZero() && stamp <= now && (now - stamp).toSec() <= .5) fresh = true;
      if (obs.cloud_->data.empty()) continue;
      for (sensor_msgs::PointCloud2ConstIterator<float> p(*obs.cloud_, "x"); p != p.end(); ++p) {
        unsigned int mx, my;
        if (worldToMap(p[0], p[1], mx, my) && getCost(mx, my) == costmap_2d::LETHAL_OBSTACLE)
          last_hit_[{ox + mx, oy + my}] = stamp;
      }
    }
    if (!current_ || !fresh) return;
    int expired = 0;
    for (auto it = last_hit_.begin(); it != last_hit_.end();) {
      const auto mx = it->first.first - ox, my = it->first.second - oy;
      if (mx < 0 || my < 0 || mx >= getSizeInCellsX() || my >= getSizeInCellsY() ||
          getCost(mx, my) != costmap_2d::LETHAL_OBSTACLE) {
        it = last_hit_.erase(it);
        continue;
      }
      double wx, wy;
      mapToWorld(mx, my, wx, wy);
      if ((now - it->second).toSec() >= keep_s_ && std::hypot(wx - x, wy - y) > near_m_) {
        setCost(mx, my, costmap_2d::NO_INFORMATION);
        touch(wx, wy, min_x, min_y, max_x, max_y);  // Recompute inflation too.
        it = last_hit_.erase(it);
        ++expired;
      } else {
        ++it;
      }
    }
    if (expired) ROS_INFO_THROTTLE(5., "Global map expired %d distant obstacle cells to unknown", expired);
  }

 private:
  double keep_s_, near_m_;
  std::map<std::pair<long, long>, ros::Time> last_hit_;
};

}  // namespace slicer_navigation

PLUGINLIB_EXPORT_CLASS(slicer_navigation::TimedObstacleLayer, costmap_2d::Layer)
