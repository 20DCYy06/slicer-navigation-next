#include "planner.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <sys/resource.h>

namespace fs = std::filesystem;
using namespace se2;

namespace {

struct Scene {
    Grid map;
    Footprint footprint;
    Pose start;
    Goal goal;
};

Scene readScene(const fs::path& path) {
    std::ifstream in(path);
    Scene s{};
    auto& g = s.map;
    auto& f = s.footprint;
    if (!(in >> g.width >> g.height >> g.resolution >> g.x0 >> g.y0
             >> f.xmin >> f.xmax >> f.ymin >> f.ymax >> s.start.x >> s.start.y >> s.start.yaw
             >> s.goal.pose.x >> s.goal.pose.y >> s.goal.pose.yaw
             >> s.goal.xy_tolerance >> s.goal.yaw_tolerance) ||
        g.width <= 0 || g.height <= 0 || g.resolution <= 0 ||
        f.xmin >= 0 || f.xmax <= 0 || f.ymin >= 0 || f.ymax <= 0 || s.goal.xy_tolerance < 0) {
        throw std::runtime_error("invalid scene header");
    }
    for (int y = 0; y < g.height; ++y) {
        std::string row;
        if (!(in >> row) || row.size() != static_cast<std::size_t>(g.width) ||
            row.find_first_not_of(".#?") != std::string::npos) throw std::runtime_error("invalid grid row");
        g.cells.insert(g.cells.end(), row.begin(), row.end());
    }
    return s;
}

struct Usage {
    double cpu_ms;
    long rss_kib;
};

Usage processUsage() {
    rusage usage{};
    getrusage(RUSAGE_SELF, &usage);
    return {1000.0 * (usage.ru_utime.tv_sec + usage.ru_stime.tv_sec)
              + .001 * (usage.ru_utime.tv_usec + usage.ru_stime.tv_usec), usage.ru_maxrss};
}

std::ofstream output(const fs::path& path) {
    std::ofstream stream(path);
    if (!stream) throw std::runtime_error("cannot write " + path.string());
    stream << std::setprecision(12);
    return stream;
}

double observedCircleClearance(const Scene& s) {
    const auto& g = s.map;
    const auto& p = s.start;
    double clearance = std::min({p.x - g.x0, p.y - g.y0,
                                 g.x0 + g.width * g.resolution - p.x,
                                 g.y0 + g.height * g.resolution - p.y});
    for (int y = 0; y < g.height; ++y) {
        for (int x = 0; x < g.width; ++x) {
            if (g.at(x, y) != '#') continue;
            const double x0 = g.x0 + x * g.resolution, y0 = g.y0 + y * g.resolution;
            const double dx = std::max({x0 - p.x, 0.0, p.x - (x0 + g.resolution)});
            const double dy = std::max({y0 - p.y, 0.0, p.y - (y0 + g.resolution)});
            clearance = std::min(clearance, std::hypot(dx, dy));
        }
    }
    return clearance - std::hypot(std::max(-s.footprint.xmin, s.footprint.xmax),
                                  std::max(-s.footprint.ymin, s.footprint.ymax));
}

std::string writePlan(const fs::path& outdir, const std::string& method, const Scene& scene,
               const Plan& plan, Usage begin, Usage end, bool explore_unknown = false) {
    auto path = output(outdir / (method + ".csv"));
    auto guide = output(outdir / (method + "_guide.csv"));
    auto windows = output(outdir / (method + "_windows.csv"));
    windows << "start_x,start_y,end_x,end_y,direct,candidate_cells,expanded,blocked_coarse_edges,elapsed_ms,status\n";
    for (const auto& window : plan.trace) {
        windows << window.start.x << ',' << window.start.y << ',' << window.end.x << ',' << window.end.y
                << ',' << window.direct << ',' << window.exits << ',' << window.expanded
                << ',' << window.blocked_edges << ',' << window.elapsed_ms << ',' << window.status << '\n';
    }
    path << "x,y,yaw,distance,turn\n";
    guide << "x,y,yaw\n";
    for (const auto& p : plan.guide) guide << p.x << ',' << p.y << ',' << p.yaw << '\n';

    const Collision collision(scene.map, scene.footprint), observed(scene.map, scene.footprint, false);
    constexpr double cap = .30;
    double length = 0, reverse = 0, turn = 0, spin = 0;
    double min_clearance = collision.clearance(scene.start, cap);
    double min_observed_clearance = observed.clearance(scene.start, cap);
    double max_goal_distance = std::hypot(scene.start.x - scene.goal.pose.x, scene.start.y - scene.goal.pose.y);
    int occupied = 0, unknown = 0, switches = 0, direction = 0;
    bool continuous = true;
    Pose prev = scene.start;
    for (const auto& segment : plan.segments) {
        const auto& [p, motion] = segment;
        continuous &= std::hypot(prev.x - p.x, prev.y - p.y) < 1e-8 &&
                      std::abs(std::remainder(prev.yaw - p.yaw, 2 * std::acos(-1.0))) < 1e-8;
        prev = advance(p, motion);
        path << p.x << ',' << p.y << ',' << p.yaw << ',' << motion.distance << ',' << motion.turn << '\n';
        length += std::abs(motion.distance);
        reverse += std::max(0.0, -motion.distance);
        turn += std::abs(motion.turn);
        if (motion.distance == 0) spin += std::abs(motion.turn);
        if (motion.distance != 0) {
            const int next = motion.distance > 0 ? 1 : -1;
            if (direction && direction != next) ++switches;
            direction = next;
        }
        if (!observed.sweepFree(p, motion)) ++occupied;
        else if (!collision.sweepFree(p, motion)) ++unknown;
        min_clearance = std::min(min_clearance, collision.sweepClearance(p, motion, cap));
        min_observed_clearance = std::min(min_observed_clearance, observed.sweepClearance(p, motion, cap));
        for (int k = 1; k <= 10; ++k) {
            const auto q = advance(p, motion, k / 10.0);
            max_goal_distance = std::max(max_goal_distance, std::hypot(q.x - scene.goal.pose.x, q.y - scene.goal.pose.y));
        }
    }
    if (!plan.segments.empty()) path << prev.x << ',' << prev.y << ',' << prev.yaw << ",0,0\n";
    const double goal_error = std::hypot(plan.end.x - scene.goal.pose.x, plan.end.y - scene.goal.pose.y);
    const double goal_yaw_error = std::abs(std::remainder(plan.end.yaw - scene.goal.pose.yaw, 2 * std::acos(-1.0)));
    if (method == "C" && (!continuous || occupied || (unknown && !explore_unknown))) {
        throw std::runtime_error("C emitted a segment that failed independent full-map sweep validation");
    }
    std::string status = plan.status;
    if (explore_unknown && (unknown || !collision.poseFree(scene.start))) {
        if (status == "success") status = "exploratory_goal";
        if (status == "local_exit") status = "exploratory_exit";
    }
    auto summary = output(outdir / (method + ".json"));
    summary << "{\n"
            << "  \"status\": \"" << status << "\",\n"
            << "  \"elapsed_ms\": " << plan.elapsed_ms << ",\n"
            << "  \"cpu_ms\": " << end.cpu_ms - begin.cpu_ms << ",\n"
            << "  \"peak_rss_kib\": " << end.rss_kib << ",\n"
            << "  \"expanded\": " << plan.expanded << ",\n"
            << "  \"windows\": " << plan.windows << ",\n"
            << "  \"blocked_global_edges\": " << plan.blocked_global_edges << ",\n"
            << "  \"exit_candidates\": " << plan.exit_candidates << ",\n"
            << "  \"segments\": " << plan.segments.size() << ",\n"
            << "  \"length_m\": " << length << ",\n"
            << "  \"turn_rad\": " << turn << ",\n"
            << "  \"in_place_turn_rad\": " << spin << ",\n"
            << "  \"reverse_m\": " << reverse << ",\n"
            << "  \"direction_changes\": " << switches << ",\n"
            << "  \"clearance_lower_bound_m\": " << min_clearance << ",\n"
            << "  \"observed_clearance_lower_bound_m\": " << min_observed_clearance << ",\n"
            << "  \"start_observed_circle_clearance_m\": " << observedCircleClearance(scene) << ",\n"
            << "  \"start_footprint_observed_clear\": " << std::boolalpha << observed.poseFree(scene.start) << ",\n"
            << "  \"start_footprint_confirmed_clear\": " << collision.poseFree(scene.start) << ",\n"
            << "  \"rejected_occupied_sweeps\": " << plan.rejected_occupied_sweeps << ",\n"
            << "  \"rejected_unknown_sweeps\": " << plan.rejected_unknown_sweeps << ",\n"
            << "  \"path_occupied_sweeps\": " << occupied << ",\n"
            << "  \"path_unknown_sweeps\": " << unknown << ",\n"
            << "  \"continuous\": " << continuous << ",\n"
            << "  \"goal_error_m\": " << goal_error << ",\n"
            << "  \"goal_yaw_error_rad\": " << goal_yaw_error << ",\n"
            << "  \"max_distance_to_goal_m\": " << max_goal_distance << "\n"
            << "}\n";
    return status;
}

void auditGuide(const Scene& scene, const fs::path& csv, const fs::path& outdir) {
    std::ifstream in(csv);
    std::string line;
    if (!std::getline(in, line)) throw std::runtime_error("empty baseline CSV");
    std::vector<Pose> points;
    while (std::getline(in, line)) {
        std::replace(line.begin(), line.end(), ',', ' ');
        std::istringstream fields(line);
        Pose p{};
        if (!(fields >> p.x >> p.y)) throw std::runtime_error("invalid A.csv record");
        points.push_back(p);
    }
    if (points.empty()) return;
    Plan audit;
    audit.segments = polylineMotions(scene.start, points, &scene.goal);
    audit.end = audit.segments.empty() ? scene.start : advance(audit.segments.back().start, audit.segments.back().motion);
    audit.status = "geometric_guide_only";
    const auto usage = processUsage();
    writePlan(outdir, "A_audit", scene, audit, usage, usage);
}

void auditDwa(const Scene& scene, const fs::path& csv, const fs::path& outdir) {
    struct Sample {
        Pose pose;
        double time, v, w;
    };
    const auto samePose = [](Pose a, Pose b) {
        return std::hypot(a.x - b.x, a.y - b.y) < 1e-8 &&
               std::abs(std::remainder(a.yaw - b.yaw, 2 * std::acos(-1.0))) < 1e-8;
    };
    std::ifstream in(csv);
    std::string line;
    if (!std::getline(in, line) || line != "x,y,yaw,t,v,w,cmd_v,cmd_w,valid") {
        throw std::runtime_error("invalid A_dwa.csv header");
    }
    Plan audit;
    audit.status = "ideal_plant_sweep";
    Sample previous{};
    bool first = true;
    while (std::getline(in, line)) {
        std::replace(line.begin(), line.end(), ',', ' ');
        std::istringstream fields(line);
        Sample next{};
        if (!(fields >> next.pose.x >> next.pose.y >> next.pose.yaw >> next.time >> next.v >> next.w)) {
            throw std::runtime_error("invalid A_dwa.csv record");
        }
        if (first) {
            if (next.time != 0 || !samePose(scene.start, next.pose)) {
                throw std::runtime_error("DWA replay starts outside the scenario initial pose");
            }
            first = false;
        } else {
            const double dt = next.time - previous.time;
            const Motion motion{.5 * (previous.v + next.v) * dt, .5 * (previous.w + next.w) * dt};
            if (!(dt > 0) || !samePose(advance(previous.pose, motion), next.pose)) {
                throw std::runtime_error("DWA replay has a discontinuous ideal-plant step");
            }
            audit.segments.push_back({previous.pose, motion});
        }
        previous = next;
    }
    if (first) throw std::runtime_error("empty A_dwa.csv track");
    audit.end = previous.pose;
    const auto usage = processUsage();
    writePlan(outdir, "A_dwa_audit", scene, audit, usage, usage);
}

}  // namespace

int main(int argc, char* argv[]) {
    try {
        if (argc < 3) {
            std::cerr << "Usage: hse2 SCENE.txt OUTDIR [--steps N] [--timeout-ms N] [--xy-bin M] "
                      << "[--headings N] [--window M] [--only A|B|C] [--no-edge-feedback] "
                      << "[--explore-unknown] [--audit A.csv] [--audit-dwa A_dwa.csv]\n";
            return 2;
        }
        Settings settings;
        std::string only;
        fs::path audit, dwa_audit;
        for (int i = 3; i < argc; ++i) {
            const std::string arg(argv[i]);
            if (arg == "--explore-unknown") {
                settings.explore_unknown = true;
                continue;
            }
            if (arg == "--no-edge-feedback") {
                settings.edge_feedback = false;
                continue;
            }
            if (++i >= argc) throw std::runtime_error("missing value for " + arg);
            const std::string value(argv[i]);
            if (arg == "--steps") settings.steps = std::stoi(value);
            else if (arg == "--timeout-ms") settings.timeout_ms = std::stoi(value);
            else if (arg == "--xy-bin") settings.position_bin = std::stod(value);
            else if (arg == "--headings") settings.headings = std::stoi(value);
            else if (arg == "--window") settings.window = std::stod(value);
            else if (arg == "--only") only = value;
            else if (arg == "--audit") audit = value;
            else if (arg == "--audit-dwa") dwa_audit = value;
            else throw std::runtime_error("unknown option " + arg);
        }
        if ((only != "" && only != "A" && only != "B" && only != "C") || settings.steps < 1 ||
            settings.timeout_ms < 1 || settings.position_bin < .015 || settings.position_bin > .15 ||
            settings.headings < 8 || settings.headings > 96 || settings.window < 1 || settings.window > 15) {
            throw std::runtime_error("invalid experiment settings");
        }
        const Scene scene = readScene(argv[1]);
        const fs::path outdir = argv[2];
        fs::create_directories(outdir);
        for (const std::string method : {"B", "C"}) {
            if (!only.empty() && only != method) continue;
            const auto begin = processUsage();
            const auto result = plan(scene.map, scene.footprint, scene.start, scene.goal, settings, method == "C");
            const auto end = processUsage();
            const auto status = writePlan(outdir, method, scene, result, begin, end, settings.explore_unknown);
            std::cout << method << ' ' << status << ' ' << result.elapsed_ms << " ms\n";
        }
        if (!audit.empty()) auditGuide(scene, audit, outdir);
        if (!dwa_audit.empty()) auditDwa(scene, dwa_audit, outdir);
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 2;
    }
}
