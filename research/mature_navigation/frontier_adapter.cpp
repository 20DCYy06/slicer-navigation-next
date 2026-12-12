// C ABI for upstream explore_lite's FrontierSearch (upstream source remains separate).
#include <algorithm>
#include <cstdint>
#include <limits>
#include <costmap_2d/costmap_2d.h>
#include <explore/frontier_search.h>
#include <navfn/navfn.h>

// Score possible observations only. Neither potential is a motion command or a Smac map.
extern "C" void travel_potential(const uint8_t* grid, int width, int height, double resolution,
                                 int x, int y, float* metres) {
    if (x<=0 || y<=0 || x>=width-1 || y>=height-1) {
        std::fill_n(metres,width*height,std::numeric_limits<float>::infinity());
        return;
    }
    navfn::NavFn field(width,height);
    int src[2]={x,y};
    field.setCostmap(grid,true,false);
    field.setStart(src);
    field.setGoal(src);
    field.setupNavFn(true);
    field.propNavFnDijkstra(std::max(width*height/20,width+height),false);
    for (int i=0;i<width*height;++i)
        metres[i]=field.potarr[i]<POT_HIGH ? field.potarr[i]*resolution/COST_NEUTRAL :
                  std::numeric_limits<float>::infinity();
}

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
