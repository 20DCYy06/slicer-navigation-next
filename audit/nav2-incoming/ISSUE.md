# Smac State Lattice reuses collision results and traversal cost across different incoming primitives

Local draft for review. No external submission.

## Reproduction

I reproduced this on [main at 5845a96](https://github.com/ros-navigation/navigation2/tree/5845a96a5773a0aeccde69944ee31e2ba5149e3a/nav2_smac_planner) on Linux arm64 with ROS 2 Rolling. I rebuilt the planner package and used the installed Rolling dependencies. The regression also failed on [f91333a](https://github.com/ros-navigation/navigation2/tree/f91333a0bea88ee2f01e9a42e82c2323b3ec7952/nav2_smac_planner). The example uses the package's 5 cm differential-drive primitives with a 0.5 m turning radius. There is no sensor, TF, inflation or controller dependency in the reproducer.

Apply [test.patch](test.patch) alone from the repository root. With the Nav2 dependencies available, build the test in a fresh overlay and run it.

```sh
git apply /path/to/test.patch
colcon build --packages-select nav2_smac_planner --cmake-args -DBUILD_TESTING=ON
. install/setup.sh
./build/nav2_smac_planner/test/test_lattice_node \
  --gtest_filter=NodeLatticeTest.checks_each_incoming_motion
```

Use a 50 × 50 free costmap and a radius checker. Coordinates are in cells and headings in lattice bins. The parents at (21.5, 24.5, 0) and (17.5, 22.5, 1) reach the same unvisited child at (24.5, 24.5, 0). Only the curved primitive samples cell (20, 23). The test uses the real `getNeighbors` and supplies the same graph node for the common index. Each row starts with a fresh child.

| Cell (20, 23) | Order | Expected | Observed |
| --- | --- | --- | --- |
| Lethal | Straight then curve | Accept, reject | Accept, accept |
| Lethal | Curve then straight | Reject, accept | Reject, reject |
| Cost 100 | Straight, curve, straight | Costs 0, 100, 0 | Costs 0, 0, 0 |

I also checked a rectangular footprint with x in [−0.165, 0.115] m and y in [−0.180, 0.180] m. Keep the same straight parent and child, use (16.5, 21.5, 2) as the curved parent and make (16, 26) lethal. Both parents and the endpoint pass standalone checks. Only the curve intersects the cell. With a background cost of 1 and a polygon check threshold of 1, checking either edge first still makes the next edge inherit its result. The [standalone probe](rect-probe.cpp) also exercises the mirrored case and a radial cost field.

## Why this happens

[NodeLattice::getNeighbors](https://github.com/ros-navigation/navigation2/blob/5845a96a5773a0aeccde69944ee31e2ba5149e3a/nav2_smac_planner/src/node_lattice.cpp#L451-L480) obtains a node by endpoint index, sets the candidate pose and passes the incoming primitive and direction to [isNodeValid](https://github.com/ros-navigation/navigation2/blob/5845a96a5773a0aeccde69944ee31e2ba5149e3a/nav2_smac_planner/src/node_lattice.cpp#L229-L305). A previously populated `_cell_cost` short-circuits that check. The stored validity and maximum cost can include the *previous* primitive's intermediate samples. An endpoint-only check, including the initial validation of the goal, can also populate this cache before a primitive reaches the node.

I reproduced a path-level effect with `AStarAlgorithm<NodeLattice>` on a 100 × 100 free map with the same lethal cell. I used the curved parent as the start and the shared child as the goal, exact goal tolerance, no reverse expansion and an analytic expansion length limit of zero to isolate graph expansion. Planning succeeded with a returned sample at (20.3684, 23.8096), inside the lethal cell. A length limit of 60 cells gave a different path and masked this example.

## Proposed change and scope

[fix.patch](fix.patch) drops the early return for lattice nodes. Each call checks the candidate and computes its own cost. It keeps the existing public API and layout. The same test executable failed three assertions against the original library and passed all 10 lattice tests with the patch. The additional collision checker, NodeBasic, lattice plugin and A* tests passed (25 tests). With the patch, the graph-only example returns a different path with zero sampled centers in the lethal cell.

The segment from (19.5, 23.5) to (20.5, 24.0) in that second path still cuts the corner of the cell. The patch leaves sampling unchanged. Continuous swept collision checking is a separate concern discussed in [#5329](https://github.com/ros-navigation/navigation2/issues/5329). This reproduces with the changes in [#6664](https://github.com/ros-navigation/navigation2/pull/6664) and [#6777](https://github.com/ros-navigation/navigation2/pull/6777) already present. The two incoming motions have the exact same endpoint, so continuous pose checks alone cannot distinguish them. I have not tested the same hypothesis on Hybrid A* [#5996](https://github.com/ros-navigation/navigation2/issues/5996).

I repeated the A* test with the rectangular footprint, the curved start above and a maximum analytic expansion length of 60 cells. With the original library the returned path contains poses that the very same `GridCollisionChecker` rejects on a fresh call. This also happens with a radial cost field. The patch removes the order dependence in the two-edge test. It does **not** guarantee safe paths. In four of eight obstacle variants a fresh grid check still rejects at least one returned pose after the patch. For example, primitive 11 passes over a reported path sample that the distance-based subsampling skips. I would keep that separate from the cache regression.

The trade-off is additional collision checks for previously discovered nodes. Would a small correctness fix and regression like this be useful before considering narrower caching optimizations?
