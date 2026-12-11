#include "geometry.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>

namespace se2 {
namespace {

constexpr double pi = 3.14159265358979323846;
constexpr double geometry_epsilon = 1e-10;
constexpr double sweep_point_tolerance = 0.00025;
constexpr double clearance_sample_travel = 0.02;

Motion scale(Motion motion, double fraction) {
    return {motion.distance * fraction, motion.turn * fraction};
}

int boundedIndex(double coordinate, double origin, double resolution, int count) {
    return static_cast<int>(
        std::clamp(std::floor((coordinate - origin) / resolution), 0.0, double(count - 1)));
}

double distanceToBox(double x, double y, double half_x, double half_y) {
    return std::hypot(std::max(0.0, std::abs(x) - half_x),
                      std::max(0.0, std::abs(y) - half_y));
}

bool finiteMotion(Motion motion) {
    return std::isfinite(motion.distance) && std::isfinite(motion.turn);
}

}  // namespace

char Grid::at(int x, int y) const {
    if (x < 0 || x >= width || y < 0 || y >= height) {
        return '#';
    }
    return cells[static_cast<std::size_t>(y) * width + x];
}

Pose advance(Pose pose, Motion motion, double fraction) {
    const double half_turn = motion.turn * fraction * 0.5;
    const double sinc = half_turn == 0.0 ? 1.0 : std::sin(half_turn) / half_turn;
    const double chord = motion.distance * fraction * sinc;
    return {pose.x + chord * std::cos(pose.yaw + half_turn),
            pose.y + chord * std::sin(pose.yaw + half_turn),
            pose.yaw + 2.0 * half_turn};
}

Collision::Collision(const Grid& grid, Footprint footprint, bool block_unknown)
    : grid_(grid),
      footprint_(footprint),
      max_x_(std::max(std::abs(footprint.xmin), std::abs(footprint.xmax))),
      max_y_(std::max(std::abs(footprint.ymin), std::abs(footprint.ymax))),
      corner_radius_(std::hypot(max_x_, max_y_)),
      cell_half_(0.5 * grid.resolution) {
    if (grid.width <= 0 || grid.height <= 0 ||
        grid.cells.size() != static_cast<std::size_t>(grid.width) * grid.height ||
        !(grid.resolution > 0.0) || !std::isfinite(grid.resolution) ||
        !std::isfinite(grid.x0) || !std::isfinite(grid.y0)) {
        throw std::invalid_argument("invalid occupancy grid");
    }
    if (!(footprint.xmin < footprint.xmax) || !(footprint.ymin < footprint.ymax) ||
        !std::isfinite(corner_radius_)) {
        throw std::invalid_argument("invalid rectangular footprint");
    }
    blocked_columns_.resize(grid.height);
    for (int row = 0; row < grid.height; ++row) {
        for (int column = 0; column < grid.width; ++column) {
            const char state = grid.at(column, row);
            if (state == '#' || (block_unknown && state == '?')) {
                blocked_columns_[row].push_back(column);
            }
        }
    }
}

Collision::Box Collision::bodyBox(Pose pose, double pad_x, double pad_y) const {
    const double center_x = (footprint_.xmin + footprint_.xmax) * 0.5;
    const double center_y = (footprint_.ymin + footprint_.ymax) * 0.5;
    const double half_x = (footprint_.xmax - footprint_.xmin) * 0.5 + pad_x;
    const double half_y = (footprint_.ymax - footprint_.ymin) * 0.5 + pad_y;
    const double c = std::cos(pose.yaw);
    const double s = std::sin(pose.yaw);
    return {pose.x + center_x * c - center_y * s, pose.y + center_x * s + center_y * c,
            c, s, half_x, half_y, half_x * std::abs(c) + half_y * std::abs(s),
            half_x * std::abs(s) + half_y * std::abs(c)};
}

Collision::Box Collision::sweptBox(Pose start, Motion motion) const {
    const double half_distance = std::abs(motion.distance) * 0.5;
    const double half_turn = std::abs(motion.turn) * 0.5;
    const double sin_bound = std::sin(std::min(half_turn, pi * 0.5));
    const double sin_half_bound = std::sin(std::min(half_turn, pi) * 0.5);
    const double cos_loss = 2.0 * sin_half_bound * sin_half_bound;

    // In the midpoint heading frame the base moves at most half the arc length
    // longitudinally. The lateral displacement on the circle is R*(1-cos(delta)).
    // Rotation of any body point adds x*(cos(delta)-1)-y*sin(delta) in x
    // and x*sin(delta)+y*(cos(delta)-1) in y, bounded per axis below.
    const double lateral_travel = half_turn == 0.0 ? 0.0 :
        half_distance * (cos_loss / half_turn);
    const double pad_x = half_distance + max_x_ * cos_loss + max_y_ * sin_bound;
    const double pad_y = lateral_travel + max_x_ * sin_bound + max_y_ * cos_loss;
    return bodyBox(advance(start, motion, 0.5), pad_x, pad_y);
}

double Collision::cornerTravel(Motion motion) const {
    return std::abs(motion.distance) + corner_radius_ * std::abs(motion.turn);
}

bool Collision::sweepFree(Pose from, Motion motion) const {
    return finiteMotion(motion) && intervalFree(from, motion);
}

bool Collision::intervalFree(Pose from, Motion motion) const {
    // A free enclosure certifies every pose, including both endpoints.
    if (boxFree(sweptBox(from, motion))) {
        return true;
    }
    // A translation gives an exact rectangle. Unresolved curved intervals
    // within the displacement tolerance are treated as collisions.
    if (motion.turn == 0.0 || cornerTravel(motion) * 0.5 <= sweep_point_tolerance) {
        return false;
    }
    const Motion half = scale(motion, 0.5);
    const Pose midpoint = advance(from, half);
    return poseFree(midpoint) && intervalFree(from, half) && intervalFree(midpoint, half);
}

bool Collision::poseFree(Pose pose) const {
    return boxFree(bodyBox(pose));
}

double Collision::boundaryClearance(const Box& box) const {
    if (!std::isfinite(box.x) || !std::isfinite(box.y)) {
        return 0.0;
    }
    const double right = grid_.x0 + grid_.width * grid_.resolution;
    const double top = grid_.y0 + grid_.height * grid_.resolution;
    return std::min({box.x - box.world_half_x - grid_.x0, right - box.x - box.world_half_x,
                     box.y - box.world_half_y - grid_.y0, top - box.y - box.world_half_y});
}

Collision::CellRange Collision::candidateCells(const Box& box, double padding) const {
    const double span_x = box.world_half_x + padding + geometry_epsilon;
    const double span_y = box.world_half_y + padding + geometry_epsilon;
    return {boundedIndex(box.x - span_x, grid_.x0, grid_.resolution, grid_.width),
            boundedIndex(box.x + span_x, grid_.x0, grid_.resolution, grid_.width),
            boundedIndex(box.y - span_y, grid_.y0, grid_.resolution, grid_.height),
            boundedIndex(box.y + span_y, grid_.y0, grid_.resolution, grid_.height)};
}

bool Collision::intersectsCell(const Box& box, double x, double y) const {
    const double dx = x - box.x;
    const double dy = y - box.y;
    const double projected_half_cell = cell_half_ * (std::abs(box.cos_yaw) + std::abs(box.sin_yaw));
    // Separate on either cell axis or either vehicle-box axis. Equality is contact.
    return std::abs(dx) <= box.world_half_x + cell_half_ + geometry_epsilon &&
           std::abs(dy) <= box.world_half_y + cell_half_ + geometry_epsilon &&
           std::abs(dx * box.cos_yaw + dy * box.sin_yaw) <=
               box.half_x + projected_half_cell + geometry_epsilon &&
           std::abs(-dx * box.sin_yaw + dy * box.cos_yaw) <=
               box.half_y + projected_half_cell + geometry_epsilon;
}

bool Collision::boxFree(const Box& box) const {
    if (!(boundaryClearance(box) > geometry_epsilon)) {
        return false;
    }
    const CellRange range = candidateCells(box, 0.0);
    for (int row = range.ymin; row <= range.ymax; ++row) {
        const double y = grid_.y0 + (row + 0.5) * grid_.resolution;
        const auto& blocked = blocked_columns_[row];
        for (auto it = std::lower_bound(blocked.begin(), blocked.end(), range.xmin);
             it != blocked.end() && *it <= range.xmax; ++it) {
            const double x = grid_.x0 + (*it + 0.5) * grid_.resolution;
            if (intersectsCell(box, x, y)) {
                return false;
            }
        }
    }
    return true;
}

double Collision::distanceToCell(const Box& box, double x, double y) const {
    if (intersectsCell(box, x, y)) {
        return 0.0;
    }
    const double dx = x - box.x;
    const double dy = y - box.y;
    double distance = std::hypot(dx, dy);
    for (const double sx : {-1.0, 1.0}) {
        for (const double sy : {-1.0, 1.0}) {
            const double body_x = sx * box.half_x;
            const double body_y = sy * box.half_y;
            const double cell_x = dx + sx * cell_half_;
            const double cell_y = dy + sy * cell_half_;
            // For disjoint rectangles a closest pair includes a vertex of
            // one rectangle and a point on the other (also for parallel faces).
            distance = std::min({distance,
                distanceToBox(body_x * box.cos_yaw - body_y * box.sin_yaw - dx,
                              body_x * box.sin_yaw + body_y * box.cos_yaw - dy,
                              cell_half_, cell_half_),
                distanceToBox(cell_x * box.cos_yaw + cell_y * box.sin_yaw,
                              -cell_x * box.sin_yaw + cell_y * box.cos_yaw,
                              box.half_x, box.half_y)});
        }
    }
    return distance;
}

double Collision::boxClearance(const Box& box, double cap) const {
    const double boundary = boundaryClearance(box);
    if (!(boundary > geometry_epsilon) || !(cap > 0.0)) {
        return 0.0;
    }
    double distance = std::min(cap, boundary);
    const CellRange range = candidateCells(box, distance);
    for (int row = range.ymin; row <= range.ymax; ++row) {
        const double y = grid_.y0 + (row + 0.5) * grid_.resolution;
        if (std::abs(y - box.y) - box.world_half_y - cell_half_ > distance) {
            continue;
        }
        const auto& blocked = blocked_columns_[row];
        for (auto it = std::lower_bound(blocked.begin(), blocked.end(), range.xmin);
             it != blocked.end() && *it <= range.xmax; ++it) {
            const double x = grid_.x0 + (*it + 0.5) * grid_.resolution;
            if (std::abs(x - box.x) - box.world_half_x - cell_half_ <= distance) {
                distance = std::min(distance, distanceToCell(box, x, y));
                if (distance == 0.0) {
                    return 0.0;
                }
            }
        }
    }
    return distance;
}

double Collision::clearance(Pose pose, double max_distance) const {
    return boxClearance(bodyBox(pose), max_distance);
}

double Collision::sweepClearance(Pose from, Motion motion, double max_distance) const {
    if (!finiteMotion(motion) || !(max_distance > 0.0)) {
        return 0.0;
    }
    const double travel = cornerTravel(motion);
    if (motion.turn == 0.0 || travel <= clearance_sample_travel) {
        const double bound = boxClearance(sweptBox(from, motion), max_distance);
        if (bound > 0.0 || motion.turn == 0.0 || travel * 0.5 <= sweep_point_tolerance) {
            return bound;
        }
    }
    const Motion half = scale(motion, 0.5);
    const Pose midpoint = advance(from, half);
    if (!poseFree(midpoint)) {
        return 0.0;
    }
    const double first = sweepClearance(from, half, max_distance);
    return first == 0.0 ? 0.0 : sweepClearance(midpoint, half, first);
}

}  // namespace se2
