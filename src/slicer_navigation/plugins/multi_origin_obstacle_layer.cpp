#include <algorithm>
#include <cmath>
#include <string>

#include <costmap_2d/cost_values.h>
#include <costmap_2d/obstacle_layer.h>
#include <pluginlib/class_list_macros.hpp>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

namespace slicer_navigation
{
class MultiOriginObstacleLayer : public costmap_2d::ObstacleLayer
{
  void onInitialize() override
  {
    ros::NodeHandle clear_source("~/" + name_ + "/clear");
    clear_source.param("sensor_frame", clearing_frame_, std::string("laser_link"));
    ObstacleLayer::onInitialize();
  }

  void raytraceFreespace(const costmap_2d::Observation& observation, double* min_x, double* min_y,
                         double* max_x, double* max_y) override
  {
    const sensor_msgs::PointCloud2& cloud = *observation.cloud_;
    if (cloud.data.empty())
      return;

    for (const char* name : {"origin_x", "origin_y", "origin_z"})
    {
      const int field = sensor_msgs::getPointCloud2FieldIndex(cloud, name);
      if (field < 0 || cloud.fields[field].datatype != sensor_msgs::PointField::FLOAT32 ||
          cloud.fields[field].count != 1 || cloud.fields[field].offset + sizeof(float) > cloud.point_step)
      {
        ROS_WARN_THROTTLE(5.0, "Ignoring clearing cloud without float32 %s", name);
        return;
      }
    }

    // Noetic's ObservationBuffer transforms XYZ into the map frame and
    // height-filters whole records. The three custom fields still hold
    // scan-end LiDAR-frame coordinates, at the preserved acquisition stamp.
    tf2::Transform to_map;
    try
    {
      tf2::fromMsg(tf_->lookupTransform(global_frame_, clearing_frame_, cloud.header.stamp).transform, to_map);
    }
    catch (const tf2::TransformException& error)
    {
      ROS_WARN_THROTTLE(5.0, "Ignoring clearing cloud with unavailable acquisition TF: %s", error.what());
      return;
    }

    sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
    sensor_msgs::PointCloud2ConstIterator<float> origin_x(cloud, "origin_x");
    sensor_msgs::PointCloud2ConstIterator<float> origin_y(cloud, "origin_y");
    sensor_msgs::PointCloud2ConstIterator<float> origin_z(cloud, "origin_z");
    const double map_end_x = origin_x_ + (size_x_ - 1e-6) * resolution_;
    const double map_end_y = origin_y_ + (size_y_ - 1e-6) * resolution_;
    const double range = observation.raytrace_range_;
    MarkCell clear_cell(costmap_, costmap_2d::FREE_SPACE);

    for (; x != x.end(); ++x, ++y, ++z, ++origin_x, ++origin_y, ++origin_z)
    {
      if (!std::isfinite(*x) || !std::isfinite(*y) || !std::isfinite(*z) ||
          !std::isfinite(*origin_x) || !std::isfinite(*origin_y) || !std::isfinite(*origin_z))
        continue;

      const auto origin = to_map * tf2::Vector3(*origin_x, *origin_y, *origin_z);
      unsigned int x0, y0, x1, y1;
      if (!worldToMap(origin.x(), origin.y(), x0, y0))
        continue;

      // Clip the measured segment to raytrace range and the current grid.
      const double dx = *x - origin.x(), dy = *y - origin.y();
      const double distance = std::hypot(dx, dy);
      if (distance == 0.0)
        continue;
      double scale = std::min(1.0, range / distance);
      if (*x < origin_x_)
        scale = std::min(scale, (origin_x_ - origin.x()) / dx);
      if (*x > map_end_x && dx > 0.0)
        scale = std::min(scale, (map_end_x - origin.x()) / dx);
      if (*y < origin_y_)
        scale = std::min(scale, (origin_y_ - origin.y()) / dy);
      if (*y > map_end_y && dy > 0.0)
        scale = std::min(scale, (map_end_y - origin.y()) / dy);

      const double end_x = std::max(origin_x_, origin.x() + scale * dx);
      const double end_y = std::max(origin_y_, origin.y() + scale * dy);
      if (!worldToMap(end_x, end_y, x1, y1))
        continue;
      raytraceLine(clear_cell, x0, y0, x1, y1);
      touch(origin.x(), origin.y(), min_x, min_y, max_x, max_y);
      touch(end_x, end_y, min_x, min_y, max_x, max_y);
    }
  }

  std::string clearing_frame_;
};
}  // namespace slicer_navigation

PLUGINLIB_EXPORT_CLASS(slicer_navigation::MultiOriginObstacleLayer, costmap_2d::Layer)
