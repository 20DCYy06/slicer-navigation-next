#pragma once

#include <vector>

namespace se2 {

struct Pose {
    double x, y, yaw;
};

struct Motion {
    double distance, turn;  // Signed base-frame arc length (m) and yaw change (rad).
};

struct Footprint {
    double xmin, xmax, ymin, ymax;  // Bounds relative to the base pose.
};

struct Grid {
    int width, height;
    double resolution, x0, y0;  // World coordinates of the lower-left cell corner.
    std::vector<char> cells;     // Row-major starting at y0. '.', '#', '?'.

    char at(int x, int y) const;
};

Pose advance(Pose pose, Motion motion, double fraction = 1.0);

class Collision {
public:
    // Construct once per immutable map snapshot. The grid must outlive the checker.
    Collision(const Grid& grid, Footprint footprint, bool block_unknown = true);

    bool poseFree(Pose pose) const;
    bool sweepFree(Pose from, Motion motion) const;
    double clearance(Pose pose, double max_distance) const;
    double sweepClearance(Pose from, Motion motion, double max_distance) const;

private:
    struct Box {
        double x, y, cos_yaw, sin_yaw;
        double half_x, half_y, world_half_x, world_half_y;
    };

    struct CellRange {
        int xmin, xmax, ymin, ymax;
    };

    Box bodyBox(Pose pose, double pad_x = 0.0, double pad_y = 0.0) const;
    Box sweptBox(Pose start, Motion motion) const;
    double cornerTravel(Motion motion) const;
    bool intervalFree(Pose from, Motion motion) const;
    bool boxFree(const Box& box) const;
    double boxClearance(const Box& box, double cap) const;
    double boundaryClearance(const Box& box) const;
    CellRange candidateCells(const Box& box, double padding) const;
    bool intersectsCell(const Box& box, double x, double y) const;
    double distanceToCell(const Box& box, double x, double y) const;

    const Grid& grid_;
    Footprint footprint_;
    double max_x_, max_y_, corner_radius_, cell_half_;
    std::vector<std::vector<int>> blocked_columns_;
};

}  // namespace se2
