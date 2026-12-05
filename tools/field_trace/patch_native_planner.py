#!/usr/bin/env python3
"""Insert probe points in the checked upstream planner_core.cpp copy."""
from pathlib import Path
import sys


path = Path(sys.argv[1])
source = path.read_text()
changes = (
    ('#include <global_planner/planner_core.h>',
     '#include <global_planner/planner_core.h>\n#include "native_planner_probe.hpp"'),
    ('double tolerance, std::vector<geometry_msgs::PoseStamped>& plan) {\n'
     '    boost::mutex::scoped_lock lock(mutex_);',
     'double tolerance, std::vector<geometry_msgs::PoseStamped>& plan) {\n'
     '    slicer_native_probe::Call capture(start, goal, tolerance);\n'
     '    boost::mutex::scoped_lock lock(mutex_);'),
    ('    bool found_legal = planner_->calculatePotentials(',
     '    capture.search(*costmap_, start_x, start_y, goal_x, goal_y,\n'
     '                   dynamic_cast<DijkstraExpansion*>(planner_) ? "dijkstra" : "astar",\n'
     '                   dynamic_cast<GridPath*>(path_maker_) ? "grid" : "gradient",\n'
     '                   old_navfn_behavior_, allow_unknown_, outline_map_);\n'
     '    bool found_legal = planner_->calculatePotentials('),
    ('nx * ny * 2, potential_array_);',
     'nx * ny * 2, potential_array_);\n'
     '    capture.expansion_done();'),
    ('        if (getPlanFromPotential(start_x, start_y, goal_x, goal_y, goal, plan)) {',
     '        capture.traceback_start();\n'
     '        const bool found_path = getPlanFromPotential(start_x, start_y, goal_x, goal_y, goal, plan);\n'
     '        capture.traceback_done();\n'
     '        if (found_path) {'),
    ('    publishPlan(plan);\n    delete[] potential_array_;',
     '    publishPlan(plan);\n'
     '    capture.finish(found_legal, plan.size(), potential_array_);\n'
     '    delete[] potential_array_;'),
)
for original, replacement in changes:
    if source.count(original) != 1:
        sys.exit(f"unexpected navigation 1.17.3 source at probe point {original!r}")
    source = source.replace(original, replacement, 1)
path.write_text(source)
