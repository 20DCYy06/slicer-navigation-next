// Research mapping candidate. Evaluate once per synchronized registered cloud,
// before projecting the same observation into map and odom.
#pragma once

#include <pcl/filters/radius_outlier_removal.h>
#include <sensor_msgs/LaserScan.h>
#include <sensor_msgs/PointCloud2.h>
#include <tf2/LinearMath/Transform.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <utility>
#include <vector>

namespace indoor {

struct Bounds {
    double xmin, xmax, ymin, ymax;
    bool contains(const tf2::Vector3& p) const {
        return p.x() >= xmin && p.x() <= xmax && p.y() >= ymin && p.y() <= ymax;
    }
};

struct CandidatePoint {
    tf2::Vector3 base;
    size_t row;
};

class CandidateNearFilter {
    std::vector<CandidatePoint> points_;
    std::vector<uint8_t> rejected_points_;
    std::vector<std::pair<size_t,size_t>> matches_;

public:
    const std::vector<CandidatePoint>& points() const { return points_; }
    const std::vector<uint8_t>& rejected() const { return rejected_points_; }
    struct ScanBin {
        const tf2::Vector3* point=nullptr;
        unsigned matches=0;
        bool blocked=false;
    };
    // Pointers refer to this synchronized cloud and are valid until compute().
    std::vector<ScanBin> scanBins(size_t bins, const Bounds& body) const {
        std::vector<ScanBin> result(bins);
        for (const auto& [index,bin] : matches_) {
            const auto& p=points_[index];
            auto& b=result[bin];
            b.point=&p.base;
            ++b.matches;
            // Never look past a rejected or self return, including range ties.
            if (rejected_points_[p.row] || body.contains(p.base)) b.blocked=true;
        }
        return result;
    }

    bool compute(const sensor_msgs::PointCloud2& cloud, const tf2::Transform& base_from_cloud,
                 const tf2::Vector3& laser_in_base, const sensor_msgs::LaserScan& scan,
                 const sensor_msgs::LaserScan& raw) {
        points_.clear();
        rejected_points_.clear();
        matches_.clear();
        const size_t bins = raw.ranges.size();
        const uint16_t endian = 1;
        const bool host_big = *reinterpret_cast<const uint8_t*>(&endian) == 0;
        if (bool(cloud.is_bigendian) != host_big || cloud.point_step < 12 ||
            cloud.row_step < size_t(cloud.width)*cloud.point_step ||
            cloud.data.size() < size_t(cloud.height)*cloud.row_step ||
            !std::isfinite(laser_in_base.x()) || !std::isfinite(laser_in_base.y()) ||
            !std::isfinite(laser_in_base.z()) || !bins || bins != scan.ranges.size() ||
            !std::isfinite(raw.angle_min) || !std::isfinite(raw.angle_max) ||
            !std::isfinite(raw.angle_increment) || raw.angle_increment <= 0) return false;
        uint32_t offsets[3] = {cloud.point_step, cloud.point_step, cloud.point_step};
        for (const auto& f : cloud.fields) {
            if (f.datatype != sensor_msgs::PointField::FLOAT32 || f.count != 1 ||
                f.offset > cloud.point_step-sizeof(float)) continue;
            if (f.name == "x") offsets[0] = f.offset;
            if (f.name == "y") offsets[1] = f.offset;
            if (f.name == "z") offsets[2] = f.offset;
        }
        if (std::count(offsets, offsets+3, cloud.point_step)) return false;

        rejected_points_.assign(size_t(cloud.height)*cloud.width, 0);
        points_.reserve(rejected_points_.size());
        using Point = pcl::PointXYZ;
        pcl::PointCloud<Point>::Ptr support(new pcl::PointCloud<Point>);
        pcl::PointIndices::Ptr queries(new pcl::PointIndices);
        std::vector<size_t> source_index;
        constexpr double near = .50, radius = .03;
        for (uint32_t j=0; j<cloud.height; ++j) for (uint32_t i=0; i<cloud.width; ++i) {
            const auto* bytes = cloud.data.data()+size_t(j)*cloud.row_step+size_t(i)*cloud.point_step;
            float xyz[3];
            for (int k=0; k<3; ++k) std::memcpy(&xyz[k],bytes+offsets[k],sizeof(float));
            if (!std::isfinite(xyz[0]) || !std::isfinite(xyz[1]) || !std::isfinite(xyz[2]) ||
                (xyz[0] == 0 && xyz[1] == 0 && xyz[2] == 0)) continue;
            const size_t row = size_t(j)*cloud.width+i;
            const auto p = base_from_cloud*tf2::Vector3(xyz[0],xyz[1],xyz[2]);
            if (!std::isfinite(p.x()) || !std::isfinite(p.y()) || !std::isfinite(p.z())) continue;
            points_.push_back({p,row});
            // PointXYZ and the original transformed cloud-to-scan input are float32.
            const float x=p.x(), y=p.y(), z=p.z();
            const Point d(x-laser_in_base.x(), y-laser_in_base.y(), z-laser_in_base.z());
            const double r2 = double(d.x)*d.x + double(d.y)*d.y + double(d.z)*d.z;
            // All support for an inner query is contained in 0.53 m. A small
            // floating-point margin keeps threshold ties on the outer boundary.
            constexpr double support_range = near + radius + 1e-6;
            if (r2 > 0 && r2 <= support_range*support_range) {
                const int index = static_cast<int>(support->size());
                support->points.push_back(d);
                source_index.push_back(row);
                if (r2 <= near*near) {
                    queries->indices.push_back(index);
                    rejected_points_[row] = 1;
                }
            }

            // Match only the synchronized endpoint already selected by the legacy
            // projector (after its height and arm filters). Never reproject the
            // next point in a bin after rejecting its recorded nearest endpoint.
            // The legacy scan height band applies at all distances. Only the
            // spherical 50 cm region above is submitted to the PCL filter.
            if (z < .05f || z > .50f) continue;
            const double range = std::hypot(double(x),double(y));
            if (range < raw.range_min || range > raw.range_max) continue;
            const double angle = std::atan2(double(y),double(x));
            if (angle < raw.angle_min || angle > raw.angle_max) continue;
            const size_t bin = static_cast<size_t>((angle-raw.angle_min)/raw.angle_increment);
            if (bin < bins && (std::abs(float(range)-raw.ranges[bin]) <= 1e-4 ||
                               std::abs(float(range)-scan.ranges[bin]) <= 1e-4))
                matches_.emplace_back(points_.size()-1,bin);
        }

        if (queries->indices.empty()) return true;
        support->width = support->size(); support->height = 1; support->is_dense = true;
        pcl::RadiusOutlierRemoval<Point> ror;
        ror.setInputCloud(support);
        ror.setIndices(queries);
        ror.setRadiusSearch(radius);
        ror.setMinNeighborsInRadius(3); // PCL searches nearest 4 including the query itself.
        std::vector<int> kept;
        ror.filter(kept);
        for (int i : kept) rejected_points_[source_index[i]] = 0;

        return true;
    }
};
} // namespace indoor
