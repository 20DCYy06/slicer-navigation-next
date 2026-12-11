#include "planner.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <queue>
#include <set>
#include <string>
#include <utility>

namespace se2 {
namespace {

using Clock = std::chrono::steady_clock;
constexpr double pi = 3.14159265358979323846;
constexpr double inf = std::numeric_limits<double>::infinity();
constexpr double coarse_resolution = 0.10;
constexpr double exit_strip = 0.25;
constexpr double clearance_horizon = 0.18;
constexpr std::array<int, 8> dx{1, 0, -1, 0, 1, -1, -1, 1};
constexpr std::array<int, 8> dy{0, 1, 0, -1, 1, 1, -1, -1};
using QueueItem = std::pair<double, int>;
using Queue = std::priority_queue<QueueItem, std::vector<QueueItem>, std::greater<QueueItem>>;

double angle(double yaw) { return std::remainder(yaw, 2 * pi); }

int xCell(const Grid& g, double x) { return static_cast<int>(std::floor((x - g.x0) / g.resolution)); }
int yCell(const Grid& g, double y) { return static_cast<int>(std::floor((y - g.y0) / g.resolution)); }

bool inside(const Grid& g, int x, int y) {
    return x >= 0 && x < g.width && y >= 0 && y < g.height;
}

int cell(const Grid& g, Pose p) {
    const int x = xCell(g, p.x), y = yCell(g, p.y);
    return inside(g, x, y) ? y * g.width + x : -1;
}

Pose center(const Grid& g, int idx) {
    return {g.x0 + (idx % g.width + 0.5) * g.resolution,
            g.y0 + (idx / g.width + 0.5) * g.resolution, 0};
}

double distance(Pose a, Pose b) { return std::hypot(a.x - b.x, a.y - b.y); }

bool goalReached(Pose p, const Goal& goal) {
    return distance(p, goal.pose) <= goal.xy_tolerance &&
           (goal.yaw_tolerance < 0 || std::abs(angle(p.yaw - goal.pose.yaw)) <= goal.yaw_tolerance);
}

bool goalRegionHasUnblockedPoint(const Grid& g, const Goal& goal) {
    const auto freeRadius = goal.xy_tolerance;
    const auto& p = goal.pose;
    const int x0 = std::max(0, xCell(g, p.x - freeRadius));
    const int x1 = std::min(g.width - 1, xCell(g, p.x + freeRadius));
    const int y0 = std::max(0, yCell(g, p.y - freeRadius));
    const int y1 = std::min(g.height - 1, yCell(g, p.y + freeRadius));
    for (int y = y0; y <= y1; ++y) {
        for (int x = x0; x <= x1; ++x) {
            if (g.at(x, y) == '#') continue;
            const double left = g.x0 + x * g.resolution;
            const double bottom = g.y0 + y * g.resolution;
            const Pose nearest{std::clamp(p.x, left, left + g.resolution),
                               std::clamp(p.y, bottom, bottom + g.resolution), 0};
            if (distance(nearest, p) <= freeRadius + 1e-10) return true;
        }
    }
    return false;
}

double edgeDistance(const Grid& g, Pose p) {
    return std::min({p.x - g.x0, p.y - g.y0,
                     g.x0 + g.width * g.resolution - p.x, g.y0 + g.height * g.resolution - p.y});
}

Grid localMap(const Grid& map, Pose start, const Goal& goal, double size) {
    Pose origin = start;
    // Shift within the observed map when one window can contain both full footprints.
    const double span = std::max(std::abs(start.x - goal.pose.x), std::abs(start.y - goal.pose.y));
    if (span <= size - 0.9) {
        origin.x = 0.5 * (start.x + goal.pose.x);
        origin.y = 0.5 * (start.y + goal.pose.y);
    }
    const int extent = std::min(static_cast<int>(std::ceil(size / map.resolution)),
                                std::max(map.width, map.height));
    const int w = std::min(map.width, extent), h = std::min(map.height, extent);
    const int x = std::clamp(xCell(map, origin.x) - w / 2, 0, map.width - w);
    const int y = std::clamp(yCell(map, origin.y) - h / 2, 0, map.height - h);
    Grid local{w, h, map.resolution, map.x0 + x * map.resolution, map.y0 + y * map.resolution, {}};
    local.cells.reserve(w * h);
    for (int row = y; row < y + h; ++row) {
        const auto begin = map.cells.begin() + row * map.width + x;
        local.cells.insert(local.cells.end(), begin, begin + w);
    }
    return local;
}

struct Guide {
    Grid grid;
    std::vector<double> occupied_fraction;
    std::vector<double> unknown_fraction;
    std::vector<double> remaining;
    std::vector<int> next;
    // These graph edges are query-local facts about fine-map portals.
    std::set<std::pair<int, int>> blocked;
};

std::pair<int, int> edge(int from, int to) { return std::minmax(from, to); }

Guide coarseMap(const Grid& fine) {
    Guide guide;
    const double r = coarse_resolution;
    guide.grid = {static_cast<int>(std::ceil(fine.width * fine.resolution / r - 1e-9)),
                  static_cast<int>(std::ceil(fine.height * fine.resolution / r - 1e-9)),
                  r, fine.x0, fine.y0, {}};
    auto& g = guide.grid;
    g.cells.resize(g.width * g.height, '?');
    guide.occupied_fraction.resize(g.cells.size());
    guide.unknown_fraction.resize(g.cells.size());
    for (int i = 0; i < static_cast<int>(g.cells.size()); ++i) {
        const Pose at = center(g, i);
        const double left = at.x - r / 2, right = at.x + r / 2;
        const double bottom = at.y - r / 2, top = at.y + r / 2;
        double occupied = 0, known = 0;
        for (int y = yCell(fine, bottom + 1e-9); y <= yCell(fine, top - 1e-9); ++y) {
            for (int x = xCell(fine, left + 1e-9); x <= xCell(fine, right - 1e-9); ++x) {
                if (!inside(fine, x, y) || fine.at(x, y) == '?') continue;
                const double sx = fine.x0 + x * fine.resolution;
                const double sy = fine.y0 + y * fine.resolution;
                const double overlap = std::max(0.0, std::min(right, sx + fine.resolution) - std::max(left, sx)) *
                                       std::max(0.0, std::min(top, sy + fine.resolution) - std::max(bottom, sy));
                known += overlap;
                if (fine.at(x, y) == '#') occupied += overlap;
            }
        }
        guide.occupied_fraction[i] = std::clamp(occupied / (r * r), 0.0, 1.0);
        guide.unknown_fraction[i] = std::clamp(1.0 - known / (r * r), 0.0, 1.0);
        // Mixed obstacle/free cells stay in the coarse graph until a fine-map
        // face proves that there is no opening to the neighboring tile.
        if (guide.occupied_fraction[i] > 1.0 - 1e-8) g.cells[i] = '#';
        else if (guide.unknown_fraction[i] < 1e-8) g.cells[i] = '.';
    }
    return guide;
}

void addBlockedEdges(Guide& guide, const Grid& local) {
    const Grid& g = guide.grid;
    for (int i = 0; i < static_cast<int>(g.cells.size()); ++i) {
        if (g.cells[i] == '#') continue;
        const Pose p = center(g, i);
        for (int d = 0; d < 2; ++d) {
            const int nx = i % g.width + dx[d], ny = i / g.width + dy[d];
            if (!inside(g, nx, ny) || g.at(nx, ny) == '#') continue;
            const Pose q = center(g, ny * g.width + nx);
            const double fixed = d == 0 ? (p.x + q.x) / 2 : (p.y + q.y) / 2;
            const double low = (d == 0 ? p.y : p.x) - g.resolution / 2;
            const double high = low + g.resolution;
            const double axis_origin = d == 0 ? local.y0 : local.x0;
            const int first = static_cast<int>(std::floor((low + 1e-9 - axis_origin) / local.resolution));
            const int last = static_cast<int>(std::floor((high - 1e-9 - axis_origin) / local.resolution));
            bool blocked = true;
            for (int k = first; k <= last; ++k) {
                const double varying = std::clamp(axis_origin + (k + .5) * local.resolution,
                                                  low + 1e-9, high - 1e-9);
                const int x = xCell(local, d == 0 ? fixed - 1e-8 : varying);
                const int y = yCell(local, d == 0 ? varying : fixed - 1e-8);
                const int xx = xCell(local, d == 0 ? fixed + 1e-8 : varying);
                const int yy = yCell(local, d == 0 ? varying : fixed + 1e-8);
                if (!inside(local, x, y) || !inside(local, xx, yy) ||
                    (local.at(x, y) != '#' && local.at(xx, yy) != '#')) {
                    blocked = false;
                    break;
                }
            }
            if (blocked) guide.blocked.insert(edge(i, ny * g.width + nx));
        }
    }
}

std::vector<double> obstacleDistance(const Grid& g, const std::vector<double>* occupied = nullptr) {
    std::vector<double> costs(g.cells.size(), inf);
    Queue queue;
    for (int i = 0; i < static_cast<int>(g.cells.size()); ++i) {
        if (occupied ? (*occupied)[i] <= 1e-8 : g.cells[i] != '#') continue;
        costs[i] = 0;
        queue.emplace(0, i);
    }
    while (!queue.empty()) {
        const auto [cost, i] = queue.top();
        queue.pop();
        if (cost != costs[i]) continue;
        for (int d = 0; d < 8; ++d) {
            const int x = i % g.width + dx[d], y = i / g.width + dy[d];
            if (!inside(g, x, y)) continue;
            const int j = y * g.width + x;
            const double next = cost + g.resolution * (d < 4 ? 1.0 : std::sqrt(2.0));
            if (next >= costs[j]) continue;
            costs[j] = next;
            queue.emplace(next, j);
        }
    }
    return costs;
}

void fillGuide(Guide& guide, const Goal& goal, const std::vector<double>& distances) {
    const Grid& g = guide.grid;
    guide.remaining.assign(g.cells.size(), inf);
    guide.next.assign(g.cells.size(), -1);
    Queue queue;
    const int target = cell(g, goal.pose);
    for (int i = 0; i < static_cast<int>(g.cells.size()); ++i) {
        if (g.cells[i] == '#') continue;
        if (i != target && distance(center(g, i), goal.pose) > goal.xy_tolerance + g.resolution / std::sqrt(2.0)) continue;
        guide.remaining[i] = 0;
        queue.emplace(0, i);
    }
    const auto pass = [&](int from, int to) {
        return g.cells[to] != '#' && guide.blocked.count(edge(from, to)) == 0;
    };
    while (!queue.empty()) {
        const auto [cost, i] = queue.top();
        queue.pop();
        if (cost != guide.remaining[i]) continue;
        for (int d = 0; d < 8; ++d) {
            const int x = i % g.width + dx[d], y = i / g.width + dy[d];
            if (!inside(g, x, y)) continue;
            const int j = y * g.width + x;
            if (!pass(i, j)) continue;
            if (d >= 4) {
                const int side_a = i / g.width * g.width + x, side_b = y * g.width + i % g.width;
                if (!pass(i, side_a) || !pass(side_a, j) || !pass(i, side_b) || !pass(side_b, j)) continue;
            }
            const double clearance = std::max(0.0, distances[j] - g.resolution / std::sqrt(2.0));
            const double soft = 0.5 * std::clamp(1.0 - clearance / 0.35, 0.0, 1.0);
            const double weight = 1.0 + soft + guide.unknown_fraction[j] + guide.occupied_fraction[j];
            const double next = cost + weight * g.resolution * (d < 4 ? 1.0 : std::sqrt(2.0));
            if (next >= guide.remaining[j]) continue;
            guide.remaining[j] = next;
            guide.next[j] = i;
            queue.emplace(next, j);
        }
    }
}

struct Targets {
    bool final;
    std::vector<double> cost;
    int exits = 0;
};

Targets targetSet(const Grid& local, const Guide& guide, const Goal& goal,
                  Footprint body, const std::unordered_set<int>& visited,
                  bool direct, bool explore_unknown, bool point_search) {
    Targets set{direct, std::vector<double>(local.cells.size(), inf), 0};
    const double margin = std::hypot(std::max(-body.xmin, body.xmax), std::max(-body.ymin, body.ymax))
                          + local.resolution;
    for (int i = 0; i < static_cast<int>(local.cells.size()); ++i) {
        if (local.cells[i] != '.' && !(explore_unknown && local.cells[i] == '?')) continue;
        const Pose p = center(local, i);
        if (set.final) {
            if (distance(p, goal.pose) <= goal.xy_tolerance + (point_search ? 0.0 : local.resolution / std::sqrt(2.0))) set.cost[i] = 0;
            continue;
        }
        const double boundary = edgeDistance(local, p);
        if (boundary < margin || boundary > margin + exit_strip) continue;
        const int j = cell(guide.grid, p);
        if (j < 0 || !std::isfinite(guide.remaining[j]) || visited.count(j)) continue;
        set.cost[i] = guide.remaining[j];
        ++set.exits;
    }
    return set;
}

bool pointNeighbor(const Grid& g, int i, int d, int& j, bool unknown_allowed = false) {
    const auto usable = [&](int x, int y) {
        return inside(g, x, y) && (g.at(x, y) == '.' || (unknown_allowed && g.at(x, y) == '?'));
    };
    const int x = i % g.width, y = i / g.width;
    const int xx = x + dx[d], yy = y + dy[d];
    if (!usable(xx, yy)) return false;
    if (d >= 4 && (!usable(xx, y) || !usable(x, yy))) return false;
    j = yy * g.width + xx;
    return true;
}

struct Potential {
    std::vector<double> remaining;
    std::vector<int> next;
};

Potential localPotential(const Grid& g, const Targets& set, bool point_search, bool explore_unknown) {
    Potential field{set.cost, std::vector<int>(g.cells.size(), -1)};
    const auto obstacle_distance = obstacleDistance(g);
    Queue queue;
    for (int i = 0; i < static_cast<int>(g.cells.size()); ++i) {
        if (std::isfinite(set.cost[i])) queue.emplace(set.cost[i], i);
    }
    while (!queue.empty()) {
        const auto [cost, i] = queue.top();
        queue.pop();
        if (cost != field.remaining[i]) continue;
        for (int d = 0; d < 8; ++d) {
            int j;
            if (!pointNeighbor(g, i, d, j, explore_unknown)) continue;
            const double step = g.resolution * (d < 4 ? 1.0 : std::sqrt(2.0));
            const double clearance = std::max(0.0, obstacle_distance[j] - g.resolution / std::sqrt(2.0));
            const double horizon = point_search ? .28 : .40;
            const double softness = point_search ? .50 : .75;
            const double weight = 1.0 + softness * std::clamp(1.0 - clearance / horizon, 0.0, 1.0)
                                  + (g.cells[j] == '?' ? .75 : 0);
            const double next = cost + step * weight;
            if (next >= field.remaining[j]) continue;
            field.remaining[j] = next;
            field.next[j] = i;
            queue.emplace(next, j);
        }
    }
    return field;
}

bool pointConnectionWithUnknown(const Grid& g, Pose start, const Goal& goal) {
    const int initial = cell(g, start);
    if (initial < 0 || g.cells[initial] == '#') return false;
    std::vector<bool> visited(g.cells.size());
    std::vector<int> search{initial};
    visited[initial] = true;
    for (std::size_t k = 0; k < search.size(); ++k) {
        const int i = search[k];
        if (distance(center(g, i), goal.pose) <= goal.xy_tolerance + g.resolution / std::sqrt(2.0)) return true;
        for (int d = 0; d < 8; ++d) {
            int j;
            if (!pointNeighbor(g, i, d, j, true) || visited[j]) continue;
            visited[j] = true;
            search.push_back(j);
        }
    }
    return false;
}

Plan pointPlan(const Grid& g, const Targets& set, const Potential& field, const Collision& collision,
               Pose start, const Goal& goal, bool explore_unknown) {
    Plan result;
    result.end = start;
    int i = cell(g, start);
    std::vector<Pose> points;
    if (!set.final || distance(start, goal.pose) > goal.xy_tolerance) {
        int prev = -1;
        while (field.next[i] >= 0) {
            const int j = field.next[i];
            if (prev >= 0 && (i % g.width - prev % g.width != j % g.width - i % g.width ||
                              i / g.width - prev / g.width != j / g.width - i / g.width)) points.push_back(center(g, i));
            prev = i;
            i = j;
            ++result.expanded;
        }
        Pose terminal = center(g, i);
        if (set.final && distance(terminal, goal.pose) > goal.xy_tolerance) {
            result.status = "goal_discretization";
            return result;
        }
        points.push_back(terminal);
    }
    // Remove grid stair-steps through line-of-sight available to a point.
    // Body clearance is evaluated on the complete realization below.
    const Collision point(g, {-1e-6, 1e-6, -1e-6, 1e-6}, !explore_unknown);
    std::vector<Pose> simplified;
    Pose anchor = start;
    for (std::size_t next = 0; next < points.size();) {
        std::size_t chosen = next;
        for (std::size_t k = next + 1; k < points.size(); ++k) {
            const Pose p = points[k];
            if (distance(anchor, p) > 1.0) break;
            const Pose along{anchor.x, anchor.y, std::atan2(p.y - anchor.y, p.x - anchor.x)};
            if (point.sweepFree(along, {distance(anchor, p), 0})) chosen = k;
        }
        anchor = points[chosen];
        simplified.push_back(anchor);
        next = chosen + 1;
    }
    result.segments = polylineMotions(start, simplified, set.final ? &goal : nullptr);
    result.status = "success";
    for (const auto& s : result.segments) {
        result.end = advance(s.start, s.motion);
        if (!collision.sweepFree(s.start, s.motion)) result.status = "unsafe_sweep";
    }
    return result;
}

struct Node {
    Pose pose;
    Motion arrival;
    double cost;
    int parent;
    int direction;
};

struct StateBins {
    const Grid& grid;
    const Settings& settings;
    int width;
    int height;

    int key(Pose pose, int direction) const {
        const int x = static_cast<int>((pose.x - grid.x0) / settings.position_bin);
        const int y = static_cast<int>((pose.y - grid.y0) / settings.position_bin);
        const int yaw = (static_cast<int>(std::lround(angle(pose.yaw) * settings.headings / (2 * pi)))
                         + settings.headings) % settings.headings;
        return ((y * width + x) * settings.headings + yaw) * 3 + direction + 1;
    }
};

std::vector<Motion> primitives(int headings) {
    const double step = 2 * pi / headings;
    std::vector<Motion> moves{{0.10, 0}, {0.20, 0}, {0.05, 0}, {-0.10, 0}, {-0.05, 0}};
    for (int sign : {-1, 1}) {
        moves.push_back({0, sign * step});
        for (int direction : {1, -1}) {
            moves.push_back({direction * .10, sign * step});
            moves.push_back({direction * .16, sign * 2 * step});
        }
    }
    return moves;
}

Plan headingPlan(const Grid& g, const Targets& set, const Potential& field,
                 const Collision& collision, const Collision& observed_obstacles, const Collision& confirmed,
                 Pose start, const Goal& goal, const Settings& settings) {
    Plan result;
    result.end = start;
    const auto deadline = Clock::now() + std::chrono::milliseconds(settings.timeout_ms);
    const auto motions = primitives(settings.headings);
    const StateBins bins{g, settings,
                         static_cast<int>(std::ceil(g.width * g.resolution / settings.position_bin)),
                         static_cast<int>(std::ceil(g.height * g.resolution / settings.position_bin))};
    std::vector<int> best(bins.width * bins.height * settings.headings * 3, -1);
    std::vector<Node> nodes{{start, {}, 0, -1, 0}};
    Queue queue;
    queue.emplace(field.remaining[cell(g, start)], 0);
    best[bins.key(start, 0)] = 0;
    int terminal = -1;
    double best_terminal_cost = inf;
    while (!queue.empty()) {
        if ((result.expanded & 31) == 0 && Clock::now() >= deadline) {
            result.status = "search_timeout";
            break;
        }
        const auto [priority, id] = queue.top();
        queue.pop();
        if (priority >= best_terminal_cost) break;
        const Node node = nodes[id];
        if (best[bins.key(node.pose, node.direction)] != id) continue;
        ++result.expanded;
        const int i = cell(g, node.pose);
        if (set.final ? goalReached(node.pose, goal) : std::isfinite(set.cost[i])) {
            if (set.final || node.cost + set.cost[i] < best_terminal_cost) {
                terminal = id;
                if (set.final) break;
                best_terminal_cost = node.cost + set.cost[i];
            }
        }
        for (const Motion& motion : motions) {
            const Pose p = advance(node.pose, motion);
            const int j = cell(g, p);
            if (j < 0 || !std::isfinite(field.remaining[j])) continue;
            const int direction = motion.distance == 0 ? node.direction : (motion.distance > 0 ? 1 : -1);
            const double turn = std::abs(motion.turn);
            const double length = std::abs(motion.distance);
            const double base = length * (motion.distance < 0 ? 1.20 : 1.0) + .13 * turn
                              + (node.direction && direction != node.direction ? .09 : 0);
            const int key = bins.key(p, direction);
            const int incumbent = best[key];
            if (incumbent >= 0 && nodes[incumbent].cost <= node.cost + base) continue;
            if (!collision.sweepFree(node.pose, motion)) {
                if (observed_obstacles.sweepFree(node.pose, motion)) ++result.rejected_unknown_sweeps;
                else ++result.rejected_occupied_sweeps;
                continue;
            }
            const double clearance = collision.clearance(p, clearance_horizon);
            const double unknown_penalty = settings.explore_unknown && !confirmed.sweepFree(node.pose, motion) ? .75 : 0;
            const double cost = node.cost + base * (1 + .55 * (1 - clearance / clearance_horizon) + unknown_penalty);
            if (incumbent >= 0 && nodes[incumbent].cost <= cost) continue;
            const int next = static_cast<int>(nodes.size());
            best[key] = next;
            nodes.push_back({p, motion, cost, id, direction});
            // The point field is a priority guide for the binned state search.
            // For exits, separate local travel from the global potential's offset.
            const double heuristic = field.remaining[j];
            queue.emplace(cost + (set.final ? 1.45 : 1.0) * heuristic, next);
        }
    }
    if (terminal < 0) return result;
    result.status = "success";
    result.end = nodes[terminal].pose;
    for (int id = terminal; nodes[id].parent >= 0; id = nodes[id].parent) {
        const Node& node = nodes[id];
        result.segments.push_back({nodes[node.parent].pose, node.arrival});
    }
    std::reverse(result.segments.begin(), result.segments.end());
    return result;
}

bool sampledGoalPose(const Grid& local, const Targets& set, const Collision& collision,
                     const Goal& goal, int headings) {
    const auto possible = [&](Pose p) {
        if (goal.yaw_tolerance >= 0) {
            for (double fraction : {0.0, -.5, .5, -1.0, 1.0}) {
                p.yaw = goal.pose.yaw + fraction * goal.yaw_tolerance;
                if (collision.poseFree(p)) return true;
            }
            return false;
        }
        for (int h = 0; h < headings; ++h) {
            p.yaw = 2 * pi * h / headings;
            if (collision.poseFree(p)) return true;
        }
        return false;
    };
    if (possible(goal.pose)) return true;
    for (int i = 0; i < static_cast<int>(local.cells.size()); ++i) {
        if (!std::isfinite(set.cost[i])) continue;
        const Pose p = center(local, i);
        if (distance(p, goal.pose) <= goal.xy_tolerance && possible(p)) return true;
    }
    return false;
}

}  // namespace

std::vector<Segment> polylineMotions(Pose pose, const std::vector<Pose>& points, const Goal* goal) {
    std::vector<Segment> motions;
    const auto add = [&](Motion motion) {
        motions.push_back({pose, motion});
        pose = advance(pose, motion);
    };
    for (const Pose& point : points) {
        const double length = distance(pose, point);
        if (length <= 1e-7) continue;
        const double heading = std::atan2(point.y - pose.y, point.x - pose.x);
        double turn = angle(heading - pose.yaw);
        const bool reverse = std::abs(turn) > pi / 2;
        if (reverse) turn = angle(heading + pi - pose.yaw);
        if (std::abs(turn) > 1e-8) add({0, turn});
        add({reverse ? -length : length, 0});
    }
    if (goal && goal->yaw_tolerance >= 0) {
        const double turn = angle(goal->pose.yaw - pose.yaw);
        if (std::abs(turn) > goal->yaw_tolerance) add({0, turn});
    }
    return motions;
}

Plan plan(const Grid& map, Footprint body, Pose start, const Goal& goal,
          const Settings& settings, bool with_heading) {
    const auto begin = Clock::now();
    Plan result;
    result.end = start;
    auto window_start = begin;
    const auto endWindow = [&](const char* status) {
        if (result.trace.empty() || result.trace.back().elapsed_ms >= 0) return;
        auto& trace = result.trace.back();
        trace.status = status;
        trace.end = result.end;
        trace.elapsed_ms = std::chrono::duration<double, std::milli>(Clock::now() - window_start).count();
    };
    const auto finish = [&](const char* status) {
        endWindow(status);
        result.status = status;
        result.elapsed_ms = std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
        return result;
    };
    const Collision map_obstacles(map, body, false), map_collision(map, body);
    if (cell(map, goal.pose) < 0) return finish("goal_outside_map");
    if (!map_obstacles.poseFree(start)) return finish("map_start_occupied");
    if (!settings.explore_unknown && !map_collision.poseFree(start)) return finish("map_start_unknown");
    if (!goalRegionHasUnblockedPoint(map, goal)) return finish("goal_region_occupied");
    if (with_heading && goal.yaw_tolerance >= 0) {
        const double step = 2 * pi / settings.headings;
        if (std::abs(std::remainder(goal.pose.yaw - start.yaw, step)) > goal.yaw_tolerance + 1e-12) {
            return finish("goal_heading_discretization");
        }
    }

    Guide guide = coarseMap(map);
    const auto obstacle_distance = obstacleDistance(guide.grid, &guide.occupied_fraction);
    std::unordered_set<int> visited{cell(guide.grid, start)};
    for (int step = 0; step < settings.steps; ++step) {
        if (step > 0) window_start = Clock::now();
        ++result.windows;
        result.trace.push_back({result.end, result.end});
        const Grid local = localMap(map, result.end, goal, settings.window);
        if (settings.edge_feedback) addBlockedEdges(guide, local);
        result.blocked_global_edges = static_cast<int>(guide.blocked.size());
        fillGuide(guide, goal, obstacle_distance);
        if (step == 0) {
            const int coarse_start = cell(guide.grid, result.end);
            for (int i = coarse_start; i >= 0; i = guide.next[i]) result.guide.push_back(center(guide.grid, i));
        }
        auto& trace = result.trace.back();
        trace.blocked_edges = result.blocked_global_edges;
        const Collision confirmed(local, body), observed(local, body, false);
        const Collision& collision = settings.explore_unknown ? observed : confirmed;
        const int initial = cell(local, result.end);
        if (!collision.poseFree(result.end)) return finish("local_window_start_blocked");
        const bool direct = cell(local, goal.pose) >= 0;
        trace.direct = direct;
        Targets targets = targetSet(local, guide, goal, body, visited, direct, settings.explore_unknown, !with_heading);
        if (direct && goalReached(result.end, goal)) return finish("success");
        Potential field = localPotential(local, targets, !with_heading, settings.explore_unknown);
        if (direct && !std::isfinite(field.remaining[initial])) {
            if (!with_heading && std::none_of(targets.cost.begin(), targets.cost.end(),
                                              [](double v) { return std::isfinite(v); }) &&
                pointConnectionWithUnknown(local, result.end, goal)) return finish("goal_discretization");
            if (!pointConnectionWithUnknown(map, result.end, goal)) return finish("map_disconnected");
            if (local.width == map.width && local.height == map.height) return finish("unknown_blocks_goal_connection");
            targets = targetSet(local, guide, goal, body, visited, false, settings.explore_unknown, !with_heading);
            field = localPotential(local, targets, !with_heading, settings.explore_unknown);
        }
        trace.direct = targets.final;
        trace.exits = targets.exits;
        result.exit_candidates += targets.exits;
        if (!std::isfinite(field.remaining[initial]) && !targets.final) {
            if (!pointConnectionWithUnknown(map, result.end, goal)) return finish("map_disconnected");
            return finish(targets.exits == 0 ? "no_guided_exit" : "no_confirmed_exit_connection");
        }

        Plan local_plan = with_heading
            ? headingPlan(local, targets, field, collision, observed, confirmed, result.end, goal, settings)
            : pointPlan(local, targets, field, collision, result.end, goal, settings.explore_unknown);
        result.expanded += local_plan.expanded;
        trace.expanded = local_plan.expanded;
        result.rejected_occupied_sweeps += local_plan.rejected_occupied_sweeps;
        result.rejected_unknown_sweeps += local_plan.rejected_unknown_sweeps;
        result.segments.insert(result.segments.end(), local_plan.segments.begin(), local_plan.segments.end());
        result.end = local_plan.end;
        const std::string status = local_plan.status;
        if (status == "search_exhausted" && targets.final &&
            !sampledGoalPose(local, targets, collision, goal, settings.headings)) {
            return finish("goal_pose_sampling_blocked");
        }
        if (status != "success" || targets.final) return finish(local_plan.status);
        if (!visited.insert(cell(guide.grid, result.end)).second) return finish("repeated_exit");
        endWindow("local_exit");
    }
    return finish("local_exit");
}

}  // namespace se2
