// Copyright 2026 Thornbots
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
// Measures scan_pose_time_offset_s from an operator-driven run or a saved bag, then replays the
// bag through the real scan adapter and EKF with the fix off and on. Never commands motion: live,
// it only subscribes and reads one lidar parameter; the replay publishes on a ROS domain of its
// own. It suggests the setting and changes nothing. See README.md, "Scan timing test".

#include <fcntl.h>
#include <signal.h>
#include <sys/prctl.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "ament_index_cpp/get_package_prefix.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/serialization.hpp"
#include "rosbag2_cpp/reader.hpp"
#include "rosbag2_cpp/writer.hpp"
#include "rosbag2_storage/storage_filter.hpp"
#include "rosbag2_storage/storage_options.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "sentry_localization/scan_timing_core.hpp"

namespace
{
using diagnostic_msgs::msg::DiagnosticArray;
using diagnostic_msgs::msg::DiagnosticStatus;
using nav_msgs::msg::Odometry;
using sensor_msgs::msg::JointState;
using sentry_localization::scan_timing::Leg;
using sentry_localization::scan_timing::Pose;
using sentry_localization::scan_timing::Recording;
using sentry_localization::scan_timing::Verdict;
namespace timing = sentry_localization::scan_timing;
namespace fs = std::filesystem;
using namespace std::chrono_literals;

const char kModeKey[] = "lidar_stamp_mode";
const char kNow[] = "now", kFirstSample[] = "first_sample";
const char kUsage[] =
  "usage: scan_timing_test [--bag DIR]\n"
  "Without --bag: guide and record a drive by remote, then measure. With it: measure a saved bag.\n"
  "  --out DIR          where to write the bag, result and logs (default scan_timing_<time>)\n"
  "  --legs N           legs needed each way (default 3, at least 2)\n"
  "  --timeout S        stop recording after this long (default 300)\n"
  "  --stamp-mode MODE  now or first_sample, if neither the lidar node nor the bag says which\n"
  "  --domain N         empty ROS domain for the replay (default 98)\n";

struct Options
{
  std::string bag, out, mode;
  int legs = 3, domain = 98;
  double timeout = 300;
};

struct UsageError : std::invalid_argument
{
  using std::invalid_argument::invalid_argument;
};

Options parse(int argc, char ** argv)
{
  Options o;
  try {
    for (int i = 1; i < argc; ++i) {
      const std::string key = argv[i];
      if (++i == argc) {throw UsageError(kUsage);}
      const std::string value = argv[i];
      if (key == "--bag") {
        o.bag = value;
      } else if (key == "--out") {
        o.out = value;
      } else if (key == "--legs") {
        o.legs = std::stoi(value);
      } else if (key == "--timeout") {
        o.timeout = std::stod(value);
      } else if (key == "--stamp-mode") {
        o.mode = value;
      } else if (key == "--domain") {
        o.domain = std::stoi(value);
      } else {
        throw UsageError(kUsage);
      }
    }
  } catch (const std::logic_error &) {  // stoi and stod too
    throw UsageError(kUsage);
  }
  if (o.legs < 2 || !(o.timeout > 0) || o.domain < 0 || o.domain > 232 ||
    (!o.mode.empty() && o.mode != kNow && o.mode != kFirstSample))
  {
    throw UsageError(kUsage);
  }
  if (o.out.empty()) {
    char name[64];
    const std::time_t now = std::time(nullptr);
    std::strftime(name, sizeof(name), "scan_timing_%Y%m%d_%H%M%S", std::localtime(&now));
    o.out = name;
  }
  return o;
}

std::string number(double value, int digits)
{
  char out[64];
  std::snprintf(out, sizeof(out), "%.*f", digits, value);
  return out;
}

std::string join(const std::vector<std::string> & items)
{
  std::string out;
  for (const auto & item : items) {out += (out.empty() ? "" : ", ") + item;}
  return out;
}

int64_t ns(const builtin_interfaces::msg::Time & t) {return t.sec * 1'000'000'000LL + t.nanosec;}

template<class Message>
Message deserialize(const rclcpp::SerializedMessage & data)
{
  Message out;
  rclcpp::Serialization<Message>().deserialize_message(&data, &out);
  return out;
}

Pose pose(const Odometry & m)
{
  return {ns(m.header.stamp), m.pose.pose.position.x, m.pose.pose.position.y,
    m.twist.twist.linear.x, m.twist.twist.linear.y};
}

// Same code for a live message and one read from a bag.
void ingest(
  Recording & recording, const std::string & topic, const rclcpp::SerializedMessage & data,
  int64_t received)
{
  recording.arrivals[topic].push_back(received);
  if (topic == "/odom") {
    recording.add_odom(pose(deserialize<Odometry>(data)));
  } else if (topic == "/scan_odom") {
    recording.add_scan(pose(deserialize<Odometry>(data)));
  } else if (topic == "/scan_odom/quality") {
    const auto m = deserialize<DiagnosticArray>(data);
    recording.good[ns(m.header.stamp)] =
      !m.status.empty() && m.status[0].level == DiagnosticStatus::OK;
  } else if (topic == "/joint_states") {
    const auto m = deserialize<JointState>(data);
    const auto head = std::find(m.name.begin(), m.name.end(), "headlink");
    const size_t i = head - m.name.begin();
    if (i < m.position.size()) {recording.head.push_back({ns(m.header.stamp), m.position[i]});}
  }
}

std::string describe(const Leg & leg)
{
  return std::string(leg.forward ? "forward" : "back") + ", " + number(leg.distance, 1) +
         " m, peak " + number(leg.peak, 1) + " m/s: " +
         (leg.problem.empty() ? "counted" : "not counted, " + leg.problem);
}

std::string describe_mode(const std::string & mode)
{
  return mode == kNow ? "now() before the read (stamp_from_first_sample false)" :
         "the sweep's first sample (stamp_from_first_sample true)";
}

// ---- Live ------------------------------------------------------------------

class Recorder : public rclcpp::Node
{
public:
  explicit Recorder(const Options & options)
  : Node("scan_timing_test"), options_(options),
    lidar_(std::make_shared<rclcpp::AsyncParametersClient>(this, "/sllidar_node")) {}

  // Returns the lidar's stamp mode, from the node or else --stamp-mode.
  std::string stamp_mode(rclcpp::Executor & executor)
  {
    std::string read;
    if (lidar_->wait_for_service(3s)) {
      auto future = lidar_->get_parameters({"stamp_from_first_sample"});
      if (executor.spin_until_future_complete(future, 3s) == rclcpp::FutureReturnCode::SUCCESS) {
        // Drivers without the parameter only know now().
        const auto values = future.get();
        const bool set = !values.empty() &&
          values[0].get_type() == rclcpp::ParameterType::PARAMETER_BOOL;
        read = set && values[0].as_bool() ? kFirstSample : kNow;
      }
    }
    if (read.empty() && options_.mode.empty()) {
      throw std::runtime_error("cannot read stamp_from_first_sample from /sllidar_node, and the "
              "offset only holds for one stamp mode; is the lidar driver running?");
    }
    if (!read.empty() && !options_.mode.empty() && read != options_.mode) {
      throw std::runtime_error(
              "--stamp-mode " + options_.mode + ", but /sllidar_node uses " + read);
    }
    return read.empty() ? options_.mode : read;
  }

  void record(rclcpp::Executor & executor, const std::string & bag, const std::string & mode)
  {
    rosbag2_storage::StorageOptions storage;
    storage.uri = bag;
    storage.custom_data[kModeKey] = mode;
    writer_.open(storage);
    // /scan, TF and joints are for matching the bag's scans again later.
    subscribe("/scan", "sensor_msgs/msg/LaserScan");
    subscribe("/scan_odom", "nav_msgs/msg/Odometry");
    subscribe("/scan_odom/quality", "diagnostic_msgs/msg/DiagnosticArray");
    subscribe("/odom", "nav_msgs/msg/Odometry");
    subscribe("/localization/odom", "nav_msgs/msg/Odometry");
    subscribe("/joint_states", "sensor_msgs/msg/JointState");
    subscribe("/tf", "tf2_msgs/msg/TFMessage");
    subscribe("/tf_static", "tf2_msgs/msg/TFMessage", rclcpp::QoS(100).transient_local());

    std::cout << "Recording to " << bag << ". Waiting for topics; keep the robot parked." <<
      std::endl;
    const auto begin = std::chrono::steady_clock::now();
    auto elapsed = [begin]() {
        return std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
      };
    std::string shown;
    size_t announced = 0;
    bool ready = false;
    double looked = 0, warned = 0;
    while (rclcpp::ok() && elapsed() < options_.timeout) {
      executor.spin_once(100ms);
      if (elapsed() - looked < 0.5 || elapsed() < 2.0) {continue;}
      looked = elapsed();
      const int64_t to = now().nanoseconds();
      const auto missing = timing::missing_topics(recording_, to - 2'000'000'000, to);
      if (!missing.empty()) {
        if (!warned || elapsed() - warned > 5.0) {
          warned = elapsed();
          std::cout << "WAITING for " << join(missing) << std::endl;
        }
        shown.clear();
        continue;
      }
      warned = 0;
      if (!ready) {
        ready = true;
        std::cout << "All topics arriving. Keep the head still. By remote, drive straight legs of "
          "at least 2 m at 2 m/s or more, forward then back along one line, starting and stopping "
          "hard. Stand still 1 s between legs.\n" << std::flush;
        if (recording_.head.empty()) {
          std::cout << "No headlink on /joint_states: head motion is NOT checked.\n";
        }
      }
      const auto legs = timing::find_legs(recording_);
      for (; announced < legs.size() && !legs[announced].pending; ++announced) {
        std::cout << "Leg " << announced + 1 << ": " << describe(legs[announced]) << '\n';
      }
      const int forward = std::max(0, options_.legs - timing::count(legs, true));
      const int back = std::max(0, options_.legs - timing::count(legs, false));
      const std::string status = "Still needed: " + std::to_string(forward) + " forward, " +
        std::to_string(back) + " back";
      if (status != shown) {std::cout << status << std::endl;}
      shown = status;
      if (!forward && !back && announced == legs.size()) {return;}
    }
    std::cout << (rclcpp::ok() ? "Time is up.\n" : "Stopped.\n");
  }

private:
  void subscribe(
    const std::string & topic, const std::string & type,
    const rclcpp::QoS & qos = rclcpp::QoS(200).best_effort())
  {
    subscriptions_.push_back(create_generic_subscription(
        topic, type, qos, [this, topic, type](std::shared_ptr<rclcpp::SerializedMessage> data) {
          const auto received = now();
          writer_.write(data, topic, type, received);
          ingest(recording_, topic, *data, received.nanoseconds());
        }));
  }

  const Options options_;
  std::shared_ptr<rclcpp::AsyncParametersClient> lidar_;
  rosbag2_cpp::Writer writer_;
  Recording recording_;
  std::vector<rclcpp::GenericSubscription::SharedPtr> subscriptions_;
};

// ---- Bag -------------------------------------------------------------------

struct Event
{
  int64_t received;
  bool scan;  // else /odom
  Odometry message;
};

struct Bag
{
  Recording recording;
  std::vector<Event> events;  // /odom and /scan_odom as received
  std::string mode;
};

Bag load(const std::string & path)
{
  Bag bag;
  rosbag2_cpp::Reader reader;
  reader.open(path);
  const auto & custom = reader.get_metadata().custom_data;
  if (custom.count(kModeKey)) {bag.mode = custom.at(kModeKey);}
  rosbag2_storage::StorageFilter filter;
  filter.topics = {"/scan", "/scan_odom", "/scan_odom/quality", "/odom", "/localization/odom",
    "/joint_states"};
  reader.set_filter(filter);
  while (reader.has_next()) {
    const auto raw = reader.read_next();
    const rclcpp::SerializedMessage data(*raw->serialized_data);
    ingest(bag.recording, raw->topic_name, data, raw->recv_timestamp);
    if (raw->topic_name == "/odom" || raw->topic_name == "/scan_odom") {
      bag.events.push_back({raw->recv_timestamp, raw->topic_name == "/scan_odom",
          deserialize<Odometry>(data)});
    }
  }
  std::stable_sort(bag.events.begin(), bag.events.end(),
    [](const Event & a, const Event & b) {return a.received < b.received;});
  return bag;
}

// ---- Replay ----------------------------------------------------------------

class Child
{
public:
  Child(const std::string & executable, std::vector<std::string> arguments, const fs::path & log)
  : name_(fs::path(executable).filename())
  {
    arguments.insert(arguments.begin(), executable);
    std::vector<char *> argv;
    for (auto & argument : arguments) {argv.push_back(argument.data());}
    argv.push_back(nullptr);
    const std::string file = log;
    pid_ = fork();
    if (pid_ == 0) {  // only async-signal-safe calls until exec
      prctl(PR_SET_PDEATHSIG, SIGKILL);
      const int fd = open(file.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
      dup2(fd, 1);
      dup2(fd, 2);
      execv(argv[0], argv.data());
      _exit(127);
    }
    if (pid_ < 0) {throw std::runtime_error("cannot start " + name_);}
  }
  Child(const Child &) = delete;
  Child & operator=(const Child &) = delete;
  ~Child()
  {
    if (!running()) {return;}
    kill(pid_, SIGINT);
    for (int i = 0; i < 300 && running(); ++i) {std::this_thread::sleep_for(10ms);}
    if (running()) {
      kill(pid_, SIGKILL);
      waitpid(pid_, nullptr, 0);
    }
  }
  bool running()
  {
    if (pid_ > 0 && waitpid(pid_, nullptr, WNOHANG) == pid_) {pid_ = -1;}
    return pid_ > 0;
  }
  const std::string & name() const {return name_;}

private:
  std::string name_;
  pid_t pid_ = -1;
};

class Replay : public rclcpp::Node
{
public:
  Replay()
  : Node("scan_timing_replay"),
    odom_(create_publisher<Odometry>("/odom", 10)),
    scan_(create_publisher<Odometry>("/scan_odom", 10)),
    fused_(create_subscription<Odometry>("/localization/odom", 1000,
      [this](Odometry::ConstSharedPtr m) {
        Pose p = pose(*m);
        p.stamp -= shift_;
        out_.push_back(p);
      })) {}

  void require_empty_domain(rclcpp::Executor & executor, int domain)
  {
    spin_for(executor, 1.0);
    for (const auto & name : get_node_names()) {
      if (name != get_fully_qualified_name() && name.rfind("/_", 0) != 0) {
        throw std::runtime_error("ROS domain " + std::to_string(domain) + " is in use by " + name +
                "; pick an empty one with --domain");
      }
    }
  }

  // Plays the events at their recorded spacing and delay; returns the EKF's output, on the
  // recording's clock. offset turns the fix on, exactly as localization.launch.py does.
  std::vector<Pose> run(
    rclcpp::Executor & executor, const std::vector<Event> & events, const double * offset,
    const fs::path & logs)
  {
    const std::string own = ament_index_cpp::get_package_prefix("sentry_localization") +
      "/lib/sentry_localization/";
    const std::string config =
      ament_index_cpp::get_package_share_directory("sentry_localization") + "/config/";
    const std::string filter = ament_index_cpp::get_package_prefix("robot_localization") +
      "/lib/robot_localization/ekf_node";
    std::vector<std::string> adapter{"--ros-args", "-r", "__node:=scan_navigation_publisher",
      "-p", "continue_navigation:=true", "-r", "/odom:=/scan_odom",
      "-r", "/localization/odom:=/localization/scan_odom",
      "-r", "/localization/anchor_odom:=/localization/odom"};
    for (const char * name : {"red_start_x", "red_start_y", "blue_start_x", "blue_start_y"}) {
      adapter.insert(adapter.end(), {"-p", std::string(name) + ":=0.0"});
    }
    const auto & start = events.front().message.pose.pose.position;
    std::string state = number(start.x, 6) + ", " + number(start.y, 6);
    for (int i = 2; i < 15; ++i) {state += ", 0.0";}
    std::vector<std::string> ekf{"--ros-args", "-r", "__node:=ekf_filter_node",
      "--params-file", config + "ekf.yaml", "-r", "odometry/filtered:=/localization/odom",
      "-p", "initial_state:=[" + state + "]"};
    if (offset) {
      adapter.insert(adapter.end(), {"-p", "stamp_offset_s:=" + number(*offset, 6)});
      ekf.insert(ekf.end(), {"--params-file", config + "ekf_late_scan.yaml"});
    }
    // The previous run's nodes must be gone, or they would count as this run's.
    const auto cleared = std::chrono::steady_clock::now() + 25s;  // past DDS's 20 s lease
    while (odom_->get_subscription_count() || scan_->get_subscription_count() ||
      fused_->get_publisher_count())
    {
      if (!rclcpp::ok() || std::chrono::steady_clock::now() > cleared) {
        throw std::runtime_error("replay: the previous run's nodes are still there");
      }
      executor.spin_once(50ms);
    }
    const std::string suffix = offset ? "_on.log" : "_off.log";
    Child children[] = {
      {own + "passthrough_odom_publisher", adapter, logs / ("adapter" + suffix)},
      {own + "ekf_input_publisher", {}, logs / ("ekf_input" + suffix)},
      {filter, ekf, logs / ("ekf" + suffix)}};
    auto check = [&children]() {
        if (!rclcpp::ok()) {throw std::runtime_error("interrupted");}
        for (auto & child : children) {
          if (!child.running()) {throw std::runtime_error("replay: " + child.name() + " exited");}
        }
      };
    const auto deadline = std::chrono::steady_clock::now() + 20s;
    while (!odom_->get_subscription_count() || !scan_->get_subscription_count() ||
      !fused_->get_publisher_count() || count_subscribers("/localization/ekf_input") < 1 ||
      count_subscribers("/localization/scan_odom") < 1 ||
      count_subscribers("/localization/odom") < 2)
    {
      check();
      if (std::chrono::steady_clock::now() > deadline) {
        throw std::runtime_error("replay: the scan adapter and EKF did not connect in 20 s");
      }
      executor.spin_once(50ms);
    }
    out_.clear();
    shift_ = now().nanoseconds() + 200'000'000 - events.front().received;
    for (const Event & event : events) {
      for (;;) {
        const int64_t left = event.received + shift_ - now().nanoseconds();
        if (left <= 0) {break;}
        executor.spin_once(std::chrono::nanoseconds(left));
      }
      check();
      Odometry m = event.message;
      m.header.stamp = rclcpp::Time(ns(m.header.stamp) + shift_);
      (event.scan ? scan_ : odom_)->publish(m);
    }
    spin_for(executor, 0.5);
    check();
    return out_;
  }

private:
  void spin_for(rclcpp::Executor & executor, double seconds)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    while (rclcpp::ok() && std::chrono::steady_clock::now() < end) {executor.spin_once(20ms);}
  }

  rclcpp::Publisher<Odometry>::SharedPtr odom_, scan_;
  int64_t shift_ = 0;
  std::vector<Pose> out_;
  rclcpp::Subscription<Odometry>::SharedPtr fused_;
};

// The counted legs' stretch of the bag, after 3 s parked for the filter to settle and the
// adapter to take its scan offset.
std::vector<Event> stretch(const Bag & bag, const std::vector<Leg> & legs)
{
  const int64_t base = bag.recording.odom.front().stamp;
  const auto counted = [](const Leg & leg) {return leg.problem.empty();};
  const auto first = std::find_if(legs.begin(), legs.end(), counted);
  const auto last = std::find_if(legs.rbegin(), legs.rend(), counted);
  const int64_t from = base + std::llround((first->start - 0.4) * 1e9);
  const int64_t to = base + std::llround((last->end + 0.7) * 1e9);
  std::vector<Event> out;
  const Event * odom = nullptr, * scan = nullptr;
  for (const Event & event : bag.events) {
    const int64_t stamp = ns(event.message.header.stamp);
    if (stamp < from || stamp > to) {continue;}
    const Event *& earliest = event.scan ? scan : odom;
    if (!earliest) {earliest = &event;}
    out.push_back(event);
  }
  std::vector<Event> parked;
  for (const auto & [event, period] : {std::pair{odom, int64_t{11'111'111}},
      std::pair{scan, int64_t{88'000'000}}})
  {
    for (int64_t back = 3'000'000'000 / period; back > 0; --back) {
      Event copy = *event;
      copy.received -= back * period;
      copy.message.header.stamp = rclcpp::Time(ns(copy.message.header.stamp) - back * period);
      copy.message.twist.twist.linear.x = copy.message.twist.twist.linear.y = 0;
      parked.push_back(copy);
    }
  }
  out.insert(out.begin(), parked.begin(), parked.end());
  std::stable_sort(out.begin(), out.end(),
    [](const Event & a, const Event & b) {return a.received < b.received;});
  const auto odom_first = std::find_if(out.begin(), out.end(),
      [](const Event & event) {return !event.scan;});
  out.erase(out.begin(), odom_first);  // its position seeds the filter
  return out;
}

struct Score {double error[2] = {}, worst = 0, speed = 0;};  // m by direction, back first; m/s

Score score(const Bag & bag, const std::vector<Leg> & legs, const std::vector<Pose> & fused)
{
  Score out;
  double weight = 0;
  for (const Leg & leg : legs) {
    if (!leg.problem.empty()) {continue;}
    const double error = timing::along_track_error(bag.recording, leg, fused);
    if (!std::isfinite(error)) {
      throw std::runtime_error("replay: the EKF gave no position for a counted leg");
    }
    out.error[leg.forward] += error / timing::count(legs, leg.forward);
    out.worst = std::max(out.worst, std::abs(error));
    out.speed += leg.peak;
    ++weight;
  }
  out.speed /= weight;
  return out;
}

// ---- Result ----------------------------------------------------------------

// Prints to the terminal and to result.txt.
class Report
{
public:
  explicit Report(const fs::path & path)
  : file_(path) {}
  void line(const std::string & text)
  {
    std::cout << text << std::endl;
    file_ << text << std::endl;
  }

private:
  std::ofstream file_;
};

int fail(Report & report, const std::string & reason)
{
  report.line("FAIL: " + reason);
  report.line("No offset was measured. Leave scan_pose_time_offset_s unset.");
  return 1;
}

int measure(const Options & options, const std::string & path, Report & report)
{
  Bag bag;
  try {
    bag = load(path);
  } catch (const std::exception & e) {
    return fail(report, "cannot read " + path + ": " + e.what());
  }
  if (!options.mode.empty() && !bag.mode.empty() && options.mode != bag.mode) {
    return fail(report, "--stamp-mode " + options.mode + ", but the bag was recorded with " +
             bag.mode);
  }
  const std::string mode = bag.mode.empty() ? options.mode : bag.mode;
  const auto & recording = bag.recording;
  int64_t from = INT64_MAX, to = 0;
  for (const auto & [topic, times] : recording.arrivals) {
    from = std::min(from, times.front());
    to = std::max(to, times.back());
  }
  if (recording.arrivals.empty()) {return fail(report, "the bag holds none of the topics");}
  const auto missing = timing::missing_topics(recording, from, std::max(to, from + 1));
  if (!missing.empty()) {return fail(report, "missing or too slow in the bag: " + join(missing));}
  if (mode.empty()) {
    return fail(report, "the bag does not say how the lidar stamped its scans; pass --stamp-mode "
             "now or first_sample if you know");
  }
  report.line("Lidar stamp: " + describe_mode(mode));
  if (recording.head.empty()) {report.line("Head motion was not checked: no headlink joint.");}
  const auto legs = timing::find_legs(recording);
  for (size_t i = 0; i < legs.size(); ++i) {
    report.line("Leg " + std::to_string(i + 1) + ": " + describe(legs[i]));
  }
  const Verdict verdict = timing::judge(recording, legs, options.legs);
  if (!verdict.problem.empty()) {return fail(report, verdict.problem);}

  // The setting is given to 1 ms, so replay with that value.
  const double offset = std::round(verdict.offset * 1e3) / 1e3;
  const auto events = stretch(bag, legs);
  std::cout << "Replaying the legs with the fix off, then on (" <<
    number(2e-9 * (events.back().received - events.front().received), 0) << " s)" << std::endl;
  Score off, on;
  try {
    const auto replay = std::make_shared<Replay>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(replay);
    replay->require_empty_domain(executor, options.domain);
    off = score(bag, legs, replay->run(executor, events, nullptr, options.out));
    on = score(bag, legs, replay->run(executor, events, &offset, options.out));
  } catch (const std::exception & e) {
    return fail(report, e.what());
  }
  // Below 2 cm the replay's own noise decides which is smaller.
  if (on.worst > std::max(off.worst, 0.02)) {
    return fail(report, "the replay is no better with the fix on (worst leg " +
             number(on.worst, 3) + " m) than off (" + number(off.worst, 3) + " m)");
  }

  report.line("PASS: rf2o positions are true " + number(1e3 * verdict.offset, 1) + " +- " +
    number(1e3 * verdict.uncertainty, 1) + " ms (95%) after their scan stamp; forward " +
    number(1e3 * verdict.forward, 1) + " ms, back " + number(1e3 * verdict.back, 1) + " ms");
  report.line("Replay, mean distance the EKF runs ahead (+) or behind (-) at " +
    number(on.speed, 1) + " m/s:");
  for (const auto & [name, value] : {std::pair{"off", &off}, std::pair{"on ", &on}}) {
    report.line(std::string("  fix ") + name + "  forward " + number(value->error[1], 3) +
      " m, back " + number(value->error[0], 3) + " m, worst leg " + number(value->worst, 3) + " m");
  }
  report.line("CHECK FIRST: wheels that slip at each start and slip back at each stop look like a "
    "delay (1 cm at 2.5 m/s reads as 4 ms). Neither the uncertainty nor the replay shows it. "
    "Repeat the test at another speed or on another surface; use the number only if both agree.");
  report.line("ONE HEADING: DO NOT USE this number alone. rf2o's timing depends on which way the lidar "
    "faces the walls, so one heading can be about 8 ms from the mean. Repeat with the robot turned "
    "90, 180 and 270 degrees, and use only the mean of the four results.");
  report.line("This heading's result (not applied): scan_pose_time_offset_s:=" + number(offset, 3));
  report.line("It holds only while the lidar is stamped by " + describe_mode(mode) +
    ". Once four headings are averaged, add the mean to AUTO_LAUNCH_ARGS in /etc/thornbots/launch.env and restart the stack.");
  return 0;
}

// Records, then replaces this process with an offline run on the new bag: Fast DDS reads its
// profile once per process, and the replay needs its own.
int live(const Options & options, char * self)
{
  const std::string bag = fs::path(options.out) / "bag";
  std::string mode;
  rclcpp::init(0, nullptr);
  try {
    const auto recorder = std::make_shared<Recorder>(options);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(recorder);
    mode = recorder->stamp_mode(executor);
    std::cout << "Lidar stamp: " << describe_mode(mode) << std::endl;
    recorder->record(executor, bag, mode);
  } catch (const std::exception & e) {
    Report report(fs::path(options.out) / "result.txt");
    return fail(report, e.what());
  }
  rclcpp::shutdown();
  std::vector<std::string> arguments{self, "--bag", bag, "--out", options.out, "--legs",
    std::to_string(options.legs), "--stamp-mode", mode, "--domain",
    std::to_string(options.domain)};
  std::vector<char *> argv;
  for (auto & argument : arguments) {argv.push_back(argument.data());}
  argv.push_back(nullptr);
  execv("/proc/self/exe", argv.data());
  throw std::runtime_error("cannot restart to measure; run it with --bag " + bag);
}

int offline(const Options & options)
{
  // Nothing the replay publishes may reach a robot: its own domain, this machine only.
  const auto share = ament_index_cpp::get_package_share_directory("sentry_localization");
  setenv("ROS_DOMAIN_ID", std::to_string(options.domain).c_str(), 1);
  setenv("FASTRTPS_DEFAULT_PROFILES_FILE", (share + "/config/fastdds_no_shm_local.xml").c_str(), 1);
  setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "SYSTEM_DEFAULT", 1);
  unsetenv("ROS_LOCALHOST_ONLY");  // it would override the range above
  rclcpp::init(0, nullptr);
  Report report(fs::path(options.out) / "result.txt");
  return measure(options, options.bag, report);
}
}  // namespace

int main(int argc, char ** argv)
{
  int result = 2;
  try {
    const Options options = parse(argc, argv);
    fs::create_directories(options.out);
    result = options.bag.empty() ? live(options, argv[0]) : offline(options);
    std::cout << "Files: " << fs::absolute(options.out).string() << std::endl;
  } catch (const UsageError & e) {
    std::cerr << e.what();
  } catch (const std::exception & e) {
    std::cerr << "scan_timing_test: " << e.what() << '\n';
  }
  rclcpp::shutdown();
  return result;
}
