#pragma once

#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <costmap_2d/costmap_2d.h>
#include <geometry_msgs/PoseStamped.h>
#include <ros/time.h>

namespace slicer_native_probe {
using Clock = std::chrono::steady_clock;
using Pose = geometry_msgs::PoseStamped;

inline long long ns(Clock::time_point time) {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(time.time_since_epoch()).count();
}

inline double ms(Clock::time_point from, Clock::time_point to) {
    return std::chrono::duration<double, std::milli>(to - from).count();
}

struct Sample {
    Pose start, goal;
    double tolerance = 0., resolution = 0., origin_x = 0., origin_y = 0.;
    double sx = 0., sy = 0., gx = 0., gy = 0.;
    bool old_coordinates = false, allow_unknown = false, outline_map = false;
    unsigned width = 0, height = 0;
    size_t poses = 0;
    const char* expander = "";
    const char* traceback = "";
    const char* result = "not_searched";
    uint64_t ros_ns = 0;
    long long monotonic_ns = 0;
    double elapsed_ms = 0., grid_copy_ms = 0., expansion_ms = 0., traceback_ms = 0., potential_copy_ms = 0.;
    std::vector<unsigned char> grid;
    std::vector<float> potential;
};

inline void pose_json(std::ostream& out, const Pose& pose) {
    const auto& p = pose.pose.position;
    const auto& q = pose.pose.orientation;
    out << "{\"stamp_ns\":" << pose.header.stamp.toNSec() << ",\"frame\":" << std::quoted(pose.header.frame_id)
        << ",\"position\":[" << p.x << ',' << p.y << ',' << p.z << "],\"quaternion_xyzw\":["
        << q.x << ',' << q.y << ',' << q.z << ',' << q.w << "]}";
}

// Keep file I/O out of native makePlan and the MoveBase costmap mutex.
class Writer {
 public:
    explicit Writer(const char* directory) : directory_(directory), thread_(&Writer::run, this) {}
    ~Writer() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stop_ = true;
        }
        ready_.notify_one();
        thread_.join();
    }

    void add(Sample sample) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (queue_.size() == 8) {
                std::fprintf(stderr, "Native planner probe writer backlogged, skipped %llu\n",
                             static_cast<unsigned long long>(sample.ros_ns));
                return;
            }
            queue_.push_back(std::move(sample));
        }
        ready_.notify_one();
    }

 private:
    template<class T>
    static bool save(const std::string& path, const std::vector<T>& bytes) {
        std::ofstream out(path, std::ios::binary | std::ios::trunc);
        out.write(reinterpret_cast<const char*>(bytes.data()), bytes.size() * sizeof(T));
        out.close();
        return out.good();
    }

    bool save_failure(const std::string& root, const Sample& s) {
        static_assert(sizeof(float) == 4, "ROS Noetic potential files require float32");
        const uint16_t endian = 1;
        const bool little = *reinterpret_cast<const unsigned char*>(&endian) == 1;
        const bool has_arrays = !s.potential.empty();
        if (has_arrays && (!save(root + ".grid.u8", s.grid) || !save(root + ".potential.f32", s.potential)))
            return false;
        std::ofstream out(root + ".json");
        out << std::setprecision(17) << std::boolalpha
            << "{\n  \"ros_ns\":" << s.ros_ns << ",\n  \"monotonic_ns\":" << s.monotonic_ns
            << ",\n  \"elapsed_ms\":" << s.elapsed_ms << ",\n  \"expansion_ms\":" << s.expansion_ms
            << ",\n  \"traceback_ms\":" << s.traceback_ms << ",\n  \"result\":" << std::quoted(s.result)
            << ",\n  \"has_search_arrays\":" << has_arrays
            << ",\n  \"width\":" << s.width << ",\n  \"height\":" << s.height
            << ",\n  \"resolution_m\":" << s.resolution
            << ",\n  \"origin_xy\":[" << s.origin_x << ',' << s.origin_y << ']'
            << ",\n  \"start_grid_xy\":[" << s.sx << ',' << s.sy << ']'
            << ",\n  \"goal_grid_xy\":[" << s.gx << ',' << s.gy << ']'
            << ",\n  \"tolerance_m\":" << s.tolerance
            << ",\n  \"expander\":" << std::quoted(s.expander) << ",\n  \"traceback\":" << std::quoted(s.traceback)
            << ",\n  \"old_navfn_behavior\":" << s.old_coordinates << ",\n  \"allow_unknown\":" << s.allow_unknown
            << ",\n  \"outline_map\":" << s.outline_map
            << ",\n  \"potential_byte_order\":\"" << (little ? "little" : "big") << "\",\n  \"start\":";
        pose_json(out, s.start);
        out << ",\n  \"goal\":";
        pose_json(out, s.goal);
        out << "\n}\n";
        out.close();
        return out.good();
    }

    void run() {
        const std::string timing = directory_ + "/native_plan_timing.csv";
        std::ofstream out(timing, std::ios::app);
        if (out && out.tellp() == 0)
            out << "ros_ns,monotonic_ns,elapsed_ms,grid_copy_ms,expansion_ms,traceback_ms,potential_copy_ms,"
                   "result,poses,width,height,expander,traceback,artifact\n";
        if (!out) std::fprintf(stderr, "Native planner probe cannot write %s\n", timing.c_str());
        for (;;) {
            Sample s;
            {
                std::unique_lock<std::mutex> lock(mutex_);
                ready_.wait(lock, [this] { return stop_ || !queue_.empty(); });
                if (queue_.empty()) return;
                s = std::move(queue_.front());
                queue_.pop_front();
            }
            std::string artifact;
            if (std::strcmp(s.result, "success") != 0) {
                const std::string base = "native_failure_" + std::to_string(s.ros_ns) + "_" +
                                         std::to_string(s.monotonic_ns);
                if (save_failure(directory_ + '/' + base, s)) artifact = base + ".json";
                else std::fprintf(stderr, "Native planner probe could not write failure %s\n", base.c_str());
            }
            out << std::setprecision(9) << s.ros_ns << ',' << s.monotonic_ns << ',' << s.elapsed_ms << ','
                << s.grid_copy_ms << ',' << s.expansion_ms << ',' << s.traceback_ms << ','
                << s.potential_copy_ms << ',' << s.result << ',' << s.poses << ','
                << s.width << ',' << s.height << ',' << s.expander << ',' << s.traceback << ',' << artifact
                << std::endl;
        }
    }

    std::string directory_;
    std::mutex mutex_;
    std::condition_variable ready_;
    std::deque<Sample> queue_;
    bool stop_ = false;
    std::thread thread_;
};

class Call {
 public:
    Call(const Pose& start, const Pose& goal, double tolerance) : directory_(directory()) {
        if (!directory_) return;
        started_ = Clock::now();
        s_.ros_ns = ros::Time::now().toNSec();
        s_.monotonic_ns = ns(started_);
        s_.start = start;
        s_.goal = goal;
        s_.tolerance = tolerance;
    }

    ~Call() {
        if (!directory_) return;
        if (std::strcmp(s_.result, "not_searched") == 0) s_.elapsed_ms = ms(started_, Clock::now());
        try {
            static Writer writer(directory_);
            writer.add(std::move(s_));
        } catch (const std::exception& error) {
            std::fprintf(stderr, "Native planner probe could not queue a record: %s\n", error.what());
        }
    }

    void search(const costmap_2d::Costmap2D& map, double sx, double sy, double gx, double gy,
                const char* expander, const char* traceback, bool old, bool unknown, bool outline) {
        if (!directory_) return;
        s_.width = map.getSizeInCellsX();
        s_.height = map.getSizeInCellsY();
        s_.resolution = map.getResolution();
        s_.origin_x = map.getOriginX();
        s_.origin_y = map.getOriginY();
        s_.sx = sx; s_.sy = sy; s_.gx = gx; s_.gy = gy;
        s_.expander = expander;
        s_.traceback = traceback;
        s_.old_coordinates = old;
        s_.allow_unknown = unknown;
        s_.outline_map = outline;
        const auto start = Clock::now();
        const auto* bytes = map.getCharMap();
        try {
            s_.grid.assign(bytes, bytes + size_t(s_.width) * s_.height);
        } catch (const std::bad_alloc&) {
            std::fputs("Native planner probe could not copy search grid\n", stderr);
        }
        s_.grid_copy_ms = ms(start, Clock::now());
        phase_start_ = Clock::now();
    }

    void expansion_done() { if (directory_) s_.expansion_ms = ms(phase_start_, Clock::now()); }
    void traceback_start() { if (directory_) phase_start_ = Clock::now(); }
    void traceback_done() { if (directory_) s_.traceback_ms = ms(phase_start_, Clock::now()); }

    void finish(bool legal_potential, size_t poses, const float* potential) {
        if (!directory_) return;
        const auto end = Clock::now();
        s_.elapsed_ms = ms(started_, end);
        s_.poses = poses;
        s_.result = poses ? "success" : legal_potential ? "traceback_failed" : "expansion_failed";
        if (poses || s_.grid.empty()) {
            s_.grid.clear();
            return;
        }
        try {
            s_.potential.assign(potential, potential + s_.grid.size());
        } catch (const std::bad_alloc&) {
            std::fputs("Native planner probe could not copy potential\n", stderr);
        }
        s_.potential_copy_ms = ms(end, Clock::now());
    }

 private:
    static const char* directory() {
        static const char* path = std::getenv("SLICER_NATIVE_PLAN_TRACE_DIR");
        return path && *path ? path : nullptr;
    }

    const char* directory_;
    Clock::time_point started_;
    Clock::time_point phase_start_;
    Sample s_;
};
}  // namespace slicer_native_probe
