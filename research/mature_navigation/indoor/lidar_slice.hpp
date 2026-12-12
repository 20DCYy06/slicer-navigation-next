// Additional current-frame evidence in the horizontal 5 cm layer containing the lidar.
// TFs, footprint and cloud must all refer to the same scan. The map is axis aligned.
#pragma once
#include "candidate_near_filter.hpp"
#include <nav_msgs/OccupancyGrid.h>
#include <tf2/LinearMath/Transform.h>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace indoor {
inline void addLidarSlice(const CandidateNearFilter& observation,
                          const tf2::Transform& map_from_base,
                          const tf2::Vector3& laser_in_base, const Bounds& body,
                          double near_range_m, double ray_limit_m, const nav_msgs::OccupancyGrid& grid,
                          const std::vector<bool>& occupied, std::vector<bool>& traversed,
                          std::vector<size_t>& extra_hits) {
    extra_hits.clear();
    const int w = grid.info.width, h = grid.info.height;
    // Map origins and cell traversal use the same exact 5 cm as the OctoMap tree.
    constexpr double res = .05;
    if (w <= 0 || h <= 0 || occupied.size() != size_t(w)*h ||
        traversed.size() != occupied.size() || std::abs(grid.info.resolution-res) > 1e-8 ||
        !(near_range_m > 0 && ray_limit_m > 0)) return;
    const tf2::Vector3 origin = map_from_base*laser_in_base;
    const auto& corner = grid.info.origin.position;
    const auto col = [&](double x) { return int(std::floor((x-corner.x)/res)); };
    const auto row = [&](double y) { return int(std::floor((y-corner.y)/res)); };
    const auto inside = [&](int x, int y) { return x >= 0 && x < w && y >= 0 && y < h; };
    if (!std::isfinite(origin.x()) || !std::isfinite(origin.y()) || !std::isfinite(laser_in_base.z()) ||
        !inside(col(origin.x()),row(origin.y()))) return;
    const double low = std::floor(laser_in_base.z()/res)*res, high = low+res;
    const double near2 = near_range_m*near_range_m;
    std::vector<bool> blocked = occupied, measured(occupied.size(), false);
    std::vector<tf2::Vector3> rays;
    rays.reserve(observation.points().size());
    for (const auto& point : observation.points()) {
        const bool accepted = !observation.rejected()[point.row];
        const auto& p = point.base;
        const tf2::Vector3 d = p-laser_in_base;
        const bool self = body.contains(p);
        // Collisions are columns. Test all external returns in the legacy height band
        // and horizontal near field, including returns discarded by angular binning.
        if (d.x()*d.x()+d.y()*d.y() <= near2 && p.z() >= .05 && p.z() <= .50) {
            const tf2::Vector3 q = map_from_base*p;
            const int x = col(q.x()), y = row(q.y());
            if (inside(x,y)) {
                const size_t k = size_t(y)*w+x;
                if (accepted && !self && !measured[k]) {
                    extra_hits.push_back(k);
                    measured[k] = true;
                }
                // Even an unconfirmed endpoint occludes supplementary clearing.
                if (!self || (p.z() >= low && p.z() < high)) blocked[k] = true;
            }
        }
        if (accepted && !self && d.length2() >= .05*.05) rays.push_back(d);
    }
    const double inf = std::numeric_limits<double>::infinity();
    for (const auto& d : rays) {
        const double length = d.length();
        // A measured ground or overhead return can traverse the optical layer
        // beyond the supplemental marking radius. Stop at the first boundary.
        double stop = std::min(1.,ray_limit_m/length);
        if (d.z() > 0) stop = std::min(stop,(high-laser_in_base.z())/d.z());
        if (d.z() < 0) stop = std::min(stop,(low-laser_in_base.z())/d.z());
        // A body-straddling cell needs a measured segment beyond the vehicle outline.
        double exit_body = 0.;
        if (body.contains(laser_in_base)) {
            const double ex = d.x()>0 ? (body.xmax-laser_in_base.x())/d.x() :
                              d.x()<0 ? (body.xmin-laser_in_base.x())/d.x() : inf;
            const double ey = d.y()>0 ? (body.ymax-laser_in_base.y())/d.y() :
                              d.y()<0 ? (body.ymin-laser_in_base.y())/d.y() : inf;
            exit_body = std::min(ex,ey);
        }
        if (stop <= exit_body) continue;
        const tf2::Vector3 delta = map_from_base.getBasis()*d;
        const double dx = delta.x(), dy = delta.y(), horizontal = std::hypot(dx,dy);
        if (horizontal < 1e-8) continue;
        int x=col(origin.x()), y=row(origin.y());
        const int sx=(dx>0)-(dx<0), sy=(dy>0)-(dy<0);
        const double ox=(origin.x()-corner.x)/res, oy=(origin.y()-corner.y)/res;
        if ((!sx && std::abs(ox-std::round(ox))<1e-8) ||
            (!sy && std::abs(oy-std::round(oy))<1e-8)) continue;
        const double step_x=sx ? res/std::abs(dx) : inf, step_y=sy ? res/std::abs(dy) : inf;
        double tx=sx ? (corner.x+(x+(sx>0))*res-origin.x())/dx : inf;
        double ty=sy ? (corner.y+(y+(sy>0))*res-origin.y())/dy : inf;
        double enter=0.;
        while (inside(x,y)) {
            const double leave=std::min(tx,ty);
            if (leave >= stop) break; // never clear the physical endpoint or a partial/clipped terminal cell
            const size_t k=size_t(y)*w+x;
            if (leave > enter) {
                if (blocked[k]) break;
                if ((leave-std::max(enter,exit_body))*horizontal > 1e-7) traversed[k]=true;
            }
            const bool cross_x=tx<=leave, cross_y=ty<=leave;
            if (cross_x && cross_y &&
                ((inside(x+sx,y) && blocked[size_t(y)*w+x+sx]) ||
                 (inside(x,y+sy) && blocked[size_t(y+sy)*w+x]))) break;
            if (cross_x) { x+=sx; tx+=step_x; }
            if (cross_y) { y+=sy; ty+=step_y; }
            enter=leave;
        }
    }
}
} // namespace indoor
