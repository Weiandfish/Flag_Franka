#include <fcntl.h>
#include <franka/robot.h>
#include <signal.h>
#include <sys/file.h>
#include <sys/poll.h>
#include <unistd.h>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <optional>
#include <ruckig/ruckig.hpp>
#include <sstream>
#include <stdexcept>
#include <thread>

using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
using Vec = std::array<double, 7>;
using Mat = std::array<double, 16>;
using V3 = Eigen::Vector3d;
using Q = Eigen::Quaterniond;
constexpr auto lifetime = 300ms;
constexpr char robot_ip[] = "172.16.0.2";
volatile sig_atomic_t interrupted = 0;
void interrupt(int) { interrupted = 1; }

struct State {
  Vec q{}, dq{};
  Mat pose{};
  franka::RobotMode mode = franka::RobotMode::kIdle;
  bool fault = false, contact = false;
  Clock::time_point sampled = Clock::now();
};
template <class A>
bool any(const A& a) {
  return std::any_of(a.begin(), a.end(), [](auto x) { return x != 0; });
}
State sample(const franka::RobotState& s) {
  return {s.q,
          s.dq,
          s.O_T_EE,
          s.robot_mode,
          static_cast<bool>(s.current_errors),
          any(s.cartesian_contact) || any(s.joint_contact) ||
              any(s.joint_collision) || any(s.cartesian_collision),
          Clock::now()};
}
Eigen::Map<const Eigen::Matrix4d> matrix(const Mat& m) {
  return Eigen::Map<const Eigen::Matrix4d>(m.data());
}
V3 xyz(const Mat& m) { return matrix(m).block<3, 1>(0, 3); }
Q rotation(const Mat& m) { return Q(matrix(m).block<3, 3>(0, 0)).normalized(); }
V3 log_rotation(const Q& r) {
  const Eigen::AngleAxisd aa(r.normalized());
  return aa.angle() * aa.axis();
}
Mat pose_at(const Mat& origin, const Vec& p) {
  Eigen::Matrix4d m = matrix(origin);
  V3 v(p[3], p[4], p[5]);
  if (v.norm() > 1e-12)
    m.block<3, 3>(0, 0) =
        (Eigen::AngleAxisd(v.norm(), v.normalized()) * rotation(origin))
            .toRotationMatrix();
  m.block<3, 1>(0, 3) += V3(p[0], p[1], p[2]);
  Mat out;
  std::copy_n(m.data(), 16, out.begin());
  return out;
}
State simulated_state() {
  State s;
  s.q = {0, -0.5, 0, -2, 0, 1.5, 0.2};
  s.pose = {1, 0, 0, 0, 0, -1, 0, 0, 0, 0, -1, 0, 0.4, 0, 0.4, 1};
  return s;
}
const char* mode_name(franka::RobotMode m) {
  switch (m) {
    case franka::RobotMode::kIdle:
      return "idle";
    case franka::RobotMode::kMove:
      return "move";
    case franka::RobotMode::kGuiding:
      return "guiding";
    case franka::RobotMode::kReflex:
      return "reflex";
    case franka::RobotMode::kUserStopped:
      return "user_stopped";
    case franka::RobotMode::kAutomaticErrorRecovery:
      return "recovery";
    default:
      return "other";
  }
}
template <class A>
void emit_array(const A& a) {
  std::cout << '[';
  for (size_t i = 0; i < a.size(); ++i) std::cout << (i ? "," : "") << a[i];
  std::cout << ']';
}
void reply(const State& s, unsigned token, bool sim, const char* status) {
  Q rot = rotation(s.pose);
  V3 p = xyz(s.pose);
  std::cout
      << std::setprecision(12) << std::boolalpha
      << "{\"v\":1,\"token\":" << token << ",\"simulated\":" << sim
      << ",\"status\":\"" << status << "\",\"mode\":\"" << mode_name(s.mode)
      << "\",\"fault\":" << s.fault << ",\"contact\":" << s.contact
      << ",\"nuc_monotonic_s\":"
      << std::chrono::duration<double>(s.sampled.time_since_epoch()).count()
      << ",\"q\":";
  emit_array(s.q);
  std::cout << ",\"dq\":";
  emit_array(s.dq);
  std::cout << ",\"pose\":";
  emit_array(Vec{p.x(), p.y(), p.z(), rot.x(), rot.y(), rot.z(), rot.w()});
  std::cout << "}" << std::endl;
}
struct Shared {
  std::mutex mutex;
  State state;
  Vec goal{};
  Clock::time_point deadline{};
  std::atomic<bool> stop{false}, done{false};
  const char* reason = "stopped";  // read after join
  std::exception_ptr error;
};
Vec checked_goal(const Vec& a, bool joint, const State& state,
                 const State& origin) {
  if (joint) {
    // Conservative working bounds for the installed FR3, in radians.
    constexpr Vec lo = {-2.70, -1.75, -2.85, -3.00, -2.75, 0.55, -3.00};
    constexpr Vec hi = {2.70, 1.75, 2.85, -0.16, 2.75, 4.45, 3.00};
    for (int i = 0; i < 7; i++)
      if (a[i] < lo[i] || a[i] > hi[i] || std::abs(a[i] - state.q[i]) > 0.12)
        throw std::runtime_error(
            "joint target exceeds working bounds or 0.12 rad lookahead");
    return a;
  }
  V3 pos(a[0], a[1], a[2]);
  Q rot(a[6], a[3], a[4], a[5]);
  if (std::abs(rot.norm() - 1) > 0.001)
    throw std::runtime_error("expected unit quaternion xyzw");
  rot.normalize();
  V3 dp = pos - xyz(origin.pose),
     rv = log_rotation(rot * rotation(origin.pose).conjugate());
  if ((pos - xyz(state.pose)).norm() > 0.035 ||
      rot.angularDistance(rotation(state.pose)) > 0.15 || dp.norm() > 0.15 ||
      rv.norm() > 0.6)
    throw std::runtime_error(
        "pose target exceeds lookahead or session envelope");
  return {dp.x(), dp.y(), dp.z(), rv.x(), rv.y(), rv.z(), 0};
}
class Trajectory {
  ruckig::Ruckig<7> otg{0.001};
  ruckig::InputParameter<7> input;
  ruckig::OutputParameter<7> output;

 public:
  Trajectory(bool joint, const Vec& initial) {
    input.current_position = initial;
    input.target_position = initial;
    for (int i = 0; i < 7; i++) {
      bool linear = !joint && i < 3;
      input.max_velocity[i] = linear ? 0.015 : 0.12;
      input.max_acceleration[i] = linear ? 0.05 : 0.4;
      input.max_jerk[i] = linear ? 0.30 : 2.0;
    }
  }
  std::pair<Vec, bool> step(const Vec& target, bool braking) {
    input.target_position = target;
    if (braking) input.control_interface = ruckig::ControlInterface::Velocity;
    auto r = otg.update(input, output);
    if (r < 0)
      throw std::runtime_error("trajectory generator rejected command");
    output.pass_to_input(input);
    return {output.new_position, braking && r == ruckig::Result::Finished};
  }
};
void run_stream(Shared& sh, franka::Robot* robot, bool joint,
                const State& origin) {
  try {
    Vec goal;
    Clock::time_point deadline;
    {
      std::lock_guard lk(sh.mutex);
      goal = sh.goal;
      deadline = sh.deadline;
    }
    std::optional<Trajectory> traj;
    bool braking = false;
    auto tick = [&](const State& s, const Vec& start) {
      const auto now = Clock::now();
      if (!traj) traj.emplace(joint, start);
      {
        std::unique_lock lk(sh.mutex, std::try_to_lock);
        if (lk.owns_lock()) {
          sh.state = s;
          goal = sh.goal;
          deadline = sh.deadline;
        }
      }
      if (!braking &&
          (interrupted || sh.stop || now >= deadline || s.contact || s.fault)) {
        braking = true;
        sh.stop = true;
        sh.reason = (s.contact || s.fault)
                        ? "robot_stop"
                        : (now >= deadline ? "watchdog" : "stopped");
      }
      return traj->step(goal, braking);
    };
    if (!robot) {
      State s = origin;
      Vec start = joint ? origin.q : Vec{};
      auto next = Clock::now();
      for (;;) {
        next += 1ms;
        s.sampled = Clock::now();
        s.mode = franka::RobotMode::kMove;
        auto [p, finished] = tick(s, start);
        if (joint) {
          for (int i = 0; i < 7; i++) s.dq[i] = (p[i] - s.q[i]) / 0.001;
          s.q = p;
        } else
          s.pose = pose_at(origin.pose, p);
        if (finished) break;
        std::this_thread::sleep_until(next);
      }
      s.mode = franka::RobotMode::kIdle;
      s.dq = {};
      std::lock_guard lk(sh.mutex);
      sh.state = s;
    } else if (joint) {
      robot->control(
          [&](const franka::RobotState& s,
              franka::Duration) -> franka::JointPositions {
            if (!traj)
              for (int i = 0; i < 7; i++)
                if (std::abs(s.q_d[i] - origin.q[i]) > 0.025)
                  throw std::runtime_error("joint start pose changed");
            auto [p, end] = tick(sample(s), s.q_d);
            franka::JointPositions cmd(p);
            return end ? franka::MotionFinished(cmd) : cmd;
          },
          franka::ControllerMode::kJointImpedance, true);
    } else {
      Vec start{};
      robot->control(
          [&](const franka::RobotState& s,
              franka::Duration) -> franka::CartesianPose {
            if (!traj) {
              const V3 dp = xyz(s.O_T_EE_c) - xyz(origin.pose);
              const V3 rv = log_rotation(rotation(s.O_T_EE_c) *
                                         rotation(origin.pose).conjugate());
              if (dp.norm() > 0.015 || rv.norm() > 0.05)
                throw std::runtime_error("Cartesian start pose changed");
              start = {dp.x(), dp.y(), dp.z(), rv.x(), rv.y(), rv.z(), 0};
            }
            auto [p, end] = tick(sample(s), start);
            franka::CartesianPose cmd(pose_at(origin.pose, p));
            return end ? franka::MotionFinished(cmd) : cmd;
          },
          franka::ControllerMode::kJointImpedance, true);
    }
    if (robot) {
      auto final = sample(robot->readOnce());
      std::lock_guard lk(sh.mutex);
      sh.state = final;
    }
  } catch (...) {
    sh.error = std::current_exception();
    sh.stop = true;
  }
  sh.done = true;
}
// One bounded newline-delimited request. Poll periodically so an orphaned SSH
// channel cannot keep an expired robot session alive.
bool next_line(std::string& line, const Shared& sh,
               Clock::time_point idle_until) {
  line.clear();
  while (!interrupted && !sh.stop && !sh.done && Clock::now() < idle_until) {
    pollfd p{STDIN_FILENO, POLLIN, 0};
    int rc = poll(&p, 1, 25);
    if (rc < 0 && errno != EINTR) throw std::runtime_error("stdin poll failed");
    if (rc <= 0) continue;
    char c;
    if (read(STDIN_FILENO, &c, 1) != 1) return false;
    if (c == '\n') return true;
    if (line.size() >= 512) throw std::runtime_error("oversized command");
    line += c;
  }
  return false;
}
int session(bool sim, const std::string& mode) {
  std::unique_ptr<franka::Robot> robot;
  if (!sim) {
    std::string path =
        "/run/user/" + std::to_string(getuid()) + "/franka-remote.lock";
    int lease =
        open(path.c_str(), O_NOFOLLOW | O_CLOEXEC | O_RDWR | O_CREAT, 0600);
    if (lease < 0 || flock(lease, LOCK_EX | LOCK_NB) != 0)
      throw std::runtime_error("NUC robot session busy or lock unavailable");
    robot = std::make_unique<franka::Robot>(robot_ip);
  }
  auto read_state = [&]() {
    return sim ? simulated_state() : sample(robot->readOnce());
  };
  Shared sh;
  State origin = read_state();
  sh.state = origin;
  unsigned token = 1;
  if (mode == "state") {
    reply(origin, token, sim, "observation");
    return 0;
  }
  const bool joint = mode == "joint";
  if (!joint && mode != "pose")
    throw std::runtime_error("expected state, joint or pose");
  if (!sim) {
    std::ifstream flag("/sys/kernel/realtime");
    int realtime = 0;
    if (!(flag >> realtime) || realtime != 1)
      throw std::runtime_error("PREEMPT_RT required");
  }
  auto check_idle = [](const State& s) {
    if (s.mode != franka::RobotMode::kIdle || s.fault || s.contact)
      throw std::runtime_error("robot must be idle without contact or errors");
    for (double v : s.dq)
      if (std::abs(v) > 0.025)
        throw std::runtime_error("robot is not stationary");
  };
  check_idle(origin);
  Clock::time_point issued = Clock::now();
  reply(origin, token, sim, "ready");
  std::thread worker;
  std::exception_ptr protocol_error;
  try {
    std::string line;
    while (next_line(
        line, sh,
        worker.joinable() ? Clock::time_point::max() : issued + 30s)) {
      std::istringstream in(line);
      std::string op, extra;
      in >> op;
      if (op == "stop" && !(in >> extra)) break;
      State s;
      if (!worker.joinable()) {
        origin = read_state();
        sh.state = origin;
      }
      {
        std::lock_guard lk(sh.mutex);
        s = sh.state;
      }
      if (op == "target") {
        unsigned provided = 0;
        Vec a{};
        if (!(in >> provided) || provided != token ||
            Clock::now() - issued >= lifetime ||
            Clock::now() - s.sampled >= lifetime)
          throw std::runtime_error("stale target or observation token");
        for (double& x : a)
          if (!(in >> x) || !std::isfinite(x))
            throw std::runtime_error("expected seven finite values");
        if (in >> extra) throw std::runtime_error("unexpected target fields");
        if (!worker.joinable()) check_idle(s);
        auto goal = checked_goal(a, joint, s, origin);
        {
          std::lock_guard lk(sh.mutex);
          if (sh.stop || (worker.joinable() && Clock::now() >= sh.deadline))
            throw std::runtime_error("stream expired");
          sh.goal = goal;
          sh.deadline = issued + lifetime;
        }
        if (!worker.joinable())
          worker =
              std::thread(run_stream, std::ref(sh), robot.get(), joint, origin);
      } else if (op != "observe" || (in >> extra))
        throw std::runtime_error("unknown or malformed command");
      issued = Clock::now();
      reply(s, ++token, sim, worker.joinable() ? "streaming" : "ready");
    }
  } catch (...) {
    protocol_error = std::current_exception();
  }
  sh.stop = true;
  if (worker.joinable()) worker.join();
  if (sh.error) std::rethrow_exception(sh.error);
  if (protocol_error) std::rethrow_exception(protocol_error);
  reply(sh.state, ++token, sim, sh.reason);
  return 0;
}
int main(int argc, char** argv) {
  signal(SIGPIPE, SIG_IGN);
  signal(SIGHUP, interrupt);
  signal(SIGTERM, interrupt);
  signal(SIGINT, interrupt);
  try {
    if (argc != 3 ||
        (std::string(argv[1]) != "sim" && std::string(argv[1]) != "live"))
      throw std::runtime_error(
          "usage: franka-remote sim|live state|joint|pose");
    return session(std::string(argv[1]) == "sim", argv[2]);
  } catch (const std::exception& e) {
    std::cerr << "franka-remote: " << e.what() << '\n';
    return 1;
  }
}
