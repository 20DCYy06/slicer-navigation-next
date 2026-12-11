// Restore a persistent map built from horizontal scans in the external localization frame.
#include <octomap/OcTree.h>
#include <chrono>
#include <iostream>
#include <memory>
#include <string>
#include <vector>
#include <algorithm>
#include <cmath>

int main(int argc, char** argv) {
    if (argc == 5 && std::string(argv[1]) == "--probe") {
        std::unique_ptr<octomap::AbstractOcTree> restored(octomap::AbstractOcTree::read(argv[2]));
        auto* tree = dynamic_cast<octomap::OcTree*>(restored.get());
        if (!tree) return 3;
        const auto* leaf = tree->search(std::stod(argv[3]), std::stod(argv[4]), .025);
        std::cout << (!leaf ? "unknown" : tree->isNodeOccupied(*leaf) ? "occupied" : "free") << '\n';
        return 0;
    }
    if (argc != 2) return 2;
    octomap::OcTree tree(.05);
    std::vector<double> durations;
    int beam_count = 0, n;
    double sx, sy;
    while (std::cin >> sx >> sy >> n) {
        octomap::Pointcloud points;
        for (int i = 0; i < n; ++i) {
            double x, y;
            if (!(std::cin >> x >> y)) return 2;
            points.push_back(x, y, .025);
        }
        auto start = std::chrono::steady_clock::now();
        tree.insertPointCloud(points, {float(sx), float(sy), .025f}, 7.0);
        durations.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now()-start).count());
        beam_count += n;
    }
    if (durations.empty() || !tree.write(argv[1])) return 2;
    std::unique_ptr<octomap::AbstractOcTree> restored(octomap::AbstractOcTree::read(argv[1]));
    auto* copy = dynamic_cast<octomap::OcTree*>(restored.get());
    if (!copy || copy->size() != tree.size()) return 3;
    int occupied = 0, free_cells = 0;
    for (auto it = tree.begin_leafs(); it != tree.end_leafs(); ++it) {
        const auto* leaf = copy->search(it.getKey(), it.getDepth());
        if (!leaf || leaf->getLogOdds() != it->getLogOdds()) return 4;
        tree.isNodeOccupied(*it) ? ++occupied : ++free_cells;
    }
    std::sort(durations.begin(), durations.end());
    std::cout << "{\"scans\":" << durations.size() << ",\"finite_beams\":" << beam_count
              << ",\"occupied_leaves\":" << occupied << ",\"free_leaves\":" << free_cells
              << ",\"insert_p95_ms\":" << durations[std::ceil(.95 * durations.size())-1]
              << ",\"all_leaf_logodds_restored\":true}\n";
}
