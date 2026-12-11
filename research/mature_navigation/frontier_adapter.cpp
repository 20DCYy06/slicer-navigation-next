// C ABI for upstream explore_lite's FrontierSearch (upstream source remains separate).
#include <algorithm>
#include <cstdint>
#include <costmap_2d/costmap_2d.h>
#include <explore/frontier_search.h>

extern "C" int frontier_groups(const uint8_t* raw, int width, int height, double resolution,
                               double ox, double oy, double px, double py, int32_t* groups) {
    costmap_2d::Costmap2D map(width, height, resolution, ox, oy);
    std::copy(raw, raw + width * height, map.getCharMap());
    std::fill(groups, groups + width * height, 0);
    frontier_exploration::FrontierSearch search(&map, 1., 1., .25);
    geometry_msgs::Point position;
    position.x = px;
    position.y = py;
    auto frontiers = search.searchFrom(position);
    int label = 0;
    for (const auto& frontier : frontiers) {
        ++label;
        auto mark = [&](const geometry_msgs::Point& point) {
            unsigned int x, y;
            if (map.worldToMap(point.x, point.y, x, y)) groups[y * width + x] = label;
        };
        mark(frontier.initial);
        for (const auto& point : frontier.points) mark(point);
    }
    return label;
}
