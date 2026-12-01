// Run only inside the opt-in Noetic move_base trace process.
#include <atomic>
#include <cinttypes>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <dlfcn.h>
#include <fcntl.h>
#include <limits.h>
#include <pthread.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <unistd.h>
#include <vector>

#include <costmap_2d/costmap_2d_ros.h>
#include <costmap_2d/costmap_2d_publisher.h>
#include <geometry_msgs/PoseStamped.h>

namespace move_base { class MoveBase; }

namespace {
constexpr char kTargetName[] = "global_costmap";
constexpr char kUpdateLoop[] = "_ZN10costmap_2d12Costmap2DROS13mapUpdateLoopEd";
constexpr char kUpdateMap[] = "_ZN10costmap_2d12Costmap2DROS9updateMapEv";
constexpr char kPublishMap[] = "_ZN10costmap_2d18Costmap2DPublisher14publishCostmapEv";
constexpr char kMakePlan[] = "_ZN9move_base8MoveBase8makePlanERKN13geometry_msgs12PoseStamped_ISaIvEEERSt6vectorIS4_SaIS4_EE";

int output = -1;
std::atomic<pthread_mutex_t*> master_mutex{nullptr};
thread_local bool global_loop = false;
thread_local const char* caller = "other";

struct HeldLock {
  unsigned depth = 0;
  int64_t began = 0;
  int64_t acquired = 0;
  const char* owner = nullptr;
};
thread_local HeldLock held_lock;

class CallerScope {
 public:
  explicit CallerScope(const char* name) : previous_(caller) { caller = name; }
  ~CallerScope() { caller = previous_; }

 private:
  const char* previous_;
};

template<typename Function>
Function original(const char* symbol)
{
  auto function = reinterpret_cast<Function>(dlsym(RTLD_NEXT, symbol));
  if (!function) {
    std::fprintf(stderr, "Costmap timing probe could not resolve %s: %s\n", symbol, dlerror());
    std::abort();
  }
  return function;
}

int64_t clock_ns(clockid_t clock = CLOCK_MONOTONIC)
{
  timespec time{};
  clock_gettime(clock, &time);
  return static_cast<int64_t>(time.tv_sec) * 1000000000 + time.tv_nsec;
}

void write_event(const char* event, const char* owner, int64_t begin, int64_t end, int64_t acquired = 0)
{
  char row[288];
  auto length = std::snprintf(row, sizeof(row), "%s,%s,%s,%d,%ld,%" PRId64 ",%" PRId64
                             ",%" PRId64 ",%" PRId64 ",%" PRId64 ",%" PRId64 "\n",
                             event, kTargetName, owner, getpid(), syscall(SYS_gettid), begin, end,
                             end - begin, acquired ? acquired - begin : 0,
                             acquired ? end - acquired : 0, clock_ns(CLOCK_REALTIME));
  if (length > 0 && static_cast<size_t>(length) < sizeof(row)) {
    const auto ignored = write(output, row, length);
    (void)ignored;
  }
}

__attribute__((constructor)) void open_output()
{
  const char* directory = std::getenv("SLICER_NATIVE_PLAN_TRACE_DIR");
  if (!directory || !*directory) {
    return;
  }
  char filename[PATH_MAX];
  auto length = std::snprintf(filename, sizeof(filename), "%s/costmap_timing.csv", directory);
  if (length < 0 || static_cast<size_t>(length) >= sizeof(filename)) {
    std::fputs("Costmap timing trace output path is too long\n", stderr);
    std::abort();
  }
  output = open(filename, O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC, 0600);
  if (output < 0) {
    std::perror(filename);
    std::abort();
  }
  struct stat status{};
  if (fstat(output, &status) == 0 && status.st_size == 0) {
    static constexpr char header[] = "event,costmap,caller,pid,tid,begin_monotonic_ns,end_monotonic_ns,"
                                     "duration_ns,wait_ns,hold_ns,record_realtime_ns\n";
    const auto ignored = write(output, header, sizeof(header) - 1);
    (void)ignored;
  }
}
}  // namespace

extern "C" int pthread_mutex_lock(pthread_mutex_t* mutex) noexcept
{
  static const auto lock = original<int (*)(pthread_mutex_t*)>("pthread_mutex_lock");
  if (mutex != master_mutex.load(std::memory_order_relaxed)) {
    return lock(mutex);
  }
  const auto begin = held_lock.depth ? 0 : clock_ns();
  const auto result = lock(mutex);
  if (result == 0 && held_lock.depth++ == 0) {
    held_lock.began = begin;
    held_lock.acquired = clock_ns();
    held_lock.owner = caller;
  }
  return result;
}

extern "C" int pthread_mutex_unlock(pthread_mutex_t* mutex) noexcept
{
  static const auto unlock = original<int (*)(pthread_mutex_t*)>("pthread_mutex_unlock");
  if (mutex != master_mutex.load(std::memory_order_relaxed) || !held_lock.depth) {
    return unlock(mutex);
  }
  auto released = held_lock.depth == 1 ? clock_ns() : 0;
  const auto result = unlock(mutex);
  if (result == 0 && --held_lock.depth == 0) {
    // Writing the row after releasing the real mutex keeps trace I/O outside the hold.
    write_event("lock", held_lock.owner, held_lock.began, released, held_lock.acquired);
  }
  return result;
}

extern "C" void traced_update_loop(costmap_2d::Costmap2DROS*, double)
    __asm__("_ZN10costmap_2d12Costmap2DROS13mapUpdateLoopEd");
extern "C" void traced_update_loop(costmap_2d::Costmap2DROS* map, double frequency)
{
  static const auto loop = original<decltype(&traced_update_loop)>(kUpdateLoop);
  if (output < 0 || map->getName() != kTargetName) {
    loop(map, frequency);
    return;
  }
  global_loop = true;
  master_mutex.store(map->getCostmap()->getMutex()->native_handle(), std::memory_order_relaxed);
  loop(map, frequency);
  master_mutex.store(nullptr, std::memory_order_relaxed);
  global_loop = false;
}

extern "C" void traced_update_map(costmap_2d::Costmap2DROS*)
    __asm__("_ZN10costmap_2d12Costmap2DROS9updateMapEv");
extern "C" void traced_update_map(costmap_2d::Costmap2DROS* map)
{
  static const auto update = original<decltype(&traced_update_map)>(kUpdateMap);
  if (!global_loop) {
    update(map);
    return;
  }
  CallerScope scope("map_update");
  const auto begin = clock_ns();
  update(map);
  write_event("update", caller, begin, clock_ns());
}

extern "C" void traced_publish_map(costmap_2d::Costmap2DPublisher*)
    __asm__("_ZN10costmap_2d18Costmap2DPublisher14publishCostmapEv");
extern "C" void traced_publish_map(costmap_2d::Costmap2DPublisher* publisher)
{
  static const auto publish = original<decltype(&traced_publish_map)>(kPublishMap);
  if (!global_loop) {
    publish(publisher);
    return;
  }
  CallerScope scope("map_publish");
  const auto begin = clock_ns();
  publish(publisher);
  write_event("publish", caller, begin, clock_ns());
}

extern "C" bool traced_make_plan(move_base::MoveBase*, const geometry_msgs::PoseStamped&,
                                 std::vector<geometry_msgs::PoseStamped>&)
    __asm__("_ZN9move_base8MoveBase8makePlanERKN13geometry_msgs12PoseStamped_ISaIvEEERSt6vectorIS4_SaIS4_EE");
extern "C" bool traced_make_plan(move_base::MoveBase* move_base, const geometry_msgs::PoseStamped& goal,
                                 std::vector<geometry_msgs::PoseStamped>& plan)
{
  static const auto make_plan = original<decltype(&traced_make_plan)>(kMakePlan);
  CallerScope scope("make_plan");
  return make_plan(move_base, goal, plan);
}
