#pragma once

#include <octomap/OcTree.h>
#include <cstdint>

namespace indoor {
// One posterior per map cell. A frame contributes at most one observation.
inline std::int8_t planningCell(octomap::OcTree& tree, octomap::OcTreeNode& belief,
                                bool hit, bool traversed, bool clear_body_interior) {
    if (hit) tree.integrateHit(&belief);
    else if (traversed) tree.integrateMiss(&belief);
    static const float occupied = octomap::logodds(.8);
    const float odds = belief.getLogOdds();
    if (odds >= occupied) return 100;
    // Only measured traversals can push the posterior below its neutral prior.
    if (!tree.isNodeOccupied(belief)) return 0;
    if (odds == 0.f && clear_body_interior) return 0;
    return -1;
}
}  // namespace indoor
