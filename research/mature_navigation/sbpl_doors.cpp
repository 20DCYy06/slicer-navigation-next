// Exercise SBPL's public incremental API on a persistent, synthetic point map.
// All path searches and edge repair run in upstream ADPlanner.
#include <sbpl/headers.h>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

int main(int argc, char** argv) {
    const bool cold = argc == 2 && std::string(argv[1]) == "--cold";
    if (argc > 1 && !cold) return 2;
    constexpr int width = 400, height = 300, wall = 200;
    constexpr double cell_m = .1;
    std::vector<unsigned char> grid(width*height, 0);
    for (int y = 0; y < height; ++y) {
        if ((y >= 140 && y < 160) || (y >= 225 && y < 245)) continue;
        grid[y*width+wall] = 254;
    }
    EnvironmentNAV2D env;
    if (!env.InitializeEnv(width,height,grid.data(),30,150,370,150,254)) return 2;
    MDPConfig config;
    env.InitializeMDPCfg(&config);
    ADPlanner planner(&env, false);
    planner.set_start(config.startstateid);
    planner.set_goal(config.goalstateid);
    planner.set_initialsolution_eps(1.0);
    planner.set_search_mode(false);
    auto trial = [&](const char* name) {
        std::vector<int> path;
        const auto started = std::chrono::steady_clock::now();
        if (cold) planner.force_planning_from_scratch();
        const bool found = planner.replan(5., &path) == 1;
        const auto elapsed = std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started);
        double length = 0.;
        int previous_x=30,previous_y=150,cross_y=-1;
        for (int id : path) {
            int x,y;
            env.GetCoordFromState(id,x,y);
            if (grid[y*width+x]>=254) throw std::runtime_error("solution crosses a blocked cell");
            if (x==wall) cross_y=y;
            length += cell_m * std::hypot(x-previous_x,y-previous_y);
            previous_x=x;
            previous_y=y;
        }
        std::cout << "RESULT " << name << " found=" << found << " path_m=" << length
                  << " gate_y_m=" << cell_m*cross_y << " expansions=" << planner.get_n_expands()
                  << " end_x=" << previous_x << " end_y=" << previous_y << " time_ms=" << elapsed.count() << '\n';
        return found && previous_x==370 && previous_y==150 && cross_y>=0;
    };
    auto gate = [&](int lower_y, unsigned char value) {
        std::vector<nav2dcell_t> changed_cells;
        for (int y=lower_y;y<lower_y+20;++y) {
            grid[y*width+wall]=value;
            env.UpdateCost(wall,y,value);
            nav2dcell_t cell;
            cell.x=wall; cell.y=y;
            changed_cells.push_back(cell);
        }
        std::vector<int> affected;
        env.GetPredsofChangedEdges(&changed_cells,&affected);
        planner.update_preds_of_changededges(&affected);
    };
    if (!trial("both_open")) return 2;
    gate(140, 254);
    if (!trial("direct_closed")) return 2;
    gate(225, 254);
    if (trial("both_closed")) return 2;
    gate(140, 0);
    if (!trial(cold ? "direct_reopened_cold" : "direct_reopened_incremental")) {
        planner.force_planning_from_scratch();
        if (!trial("direct_reopened_fresh")) return 2;
    }
}
