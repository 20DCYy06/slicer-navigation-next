#pragma once

#include "geometry.hpp"

#include <unordered_set>
#include <vector>

namespace se2 {

struct Goal {
    Pose pose;
    double xy_tolerance;
    double yaw_tolerance;
};

struct Settings {
    double window = 6.0;
    double position_bin = 0.05;
    int headings = 32;
    int timeout_ms = 1800;  // Per bounded search window.
    int steps = 1;
    bool edge_feedback = true;
    bool explore_unknown = false;
};

struct Segment {
    Pose start;
    Motion motion;
};

struct WindowTrace {
    Pose start, end;
    bool direct = false;
    int exits = 0;
    int expanded = 0;
    int blocked_edges = 0;
    double elapsed_ms = -1;
    const char* status = "pending";
};

struct Plan {
    const char* status = "search_exhausted";
    Pose end{};
    std::vector<Segment> segments;
    std::vector<Pose> guide;
    std::vector<WindowTrace> trace;
    int expanded = 0;
    int windows = 0;
    int blocked_global_edges = 0;
    int exit_candidates = 0;
    int rejected_occupied_sweeps = 0;
    int rejected_unknown_sweeps = 0;
    double elapsed_ms = 0;
};

Plan plan(const Grid& map, Footprint footprint, Pose start, const Goal& goal,
          const Settings& settings, bool with_heading);

// Geometric interpretation for the point-plan and baseline guide comparison.
std::vector<Segment> polylineMotions(Pose start, const std::vector<Pose>& points,
                                    const Goal* goal);

}  // namespace se2
