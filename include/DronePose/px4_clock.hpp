// Maps PX4 timestamps to ROS time.
//
// PX4 stamps its messages with its own clock (microseconds since boot). Over uXRCE-DDS with
// timestamp synchronisation the client converts them to the agent's clock; PX4's native
// Zenoh bridge does not, and in simulation the ROS clock (/clock) is another clock again.
// Px4Clock estimates the offset between the two from the messages themselves:
// offset = received - timestamp, and the smallest value over the last `window` is the one
// with the least transport delay, so the estimate is the true offset plus the smallest
// delay seen. A PX4 reboot or a simulation reset moves the offset by far more than any
// delay: the estimate starts again then.
#ifndef DRONE_POSE__PX4_CLOCK_HPP_
#define DRONE_POSE__PX4_CLOCK_HPP_

#include <cstdint>
#include <cstdlib>
#include <deque>
#include <optional>
#include <utility>

namespace px4_autonav
{

class Px4Clock
{
public:
  // window_ns: how long a sample counts; reset_ns: a sample this far from the estimate
  // starts a new one (clock jump).
  explicit Px4Clock(int64_t window_ns = 10'000'000'000, int64_t reset_ns = 1'000'000'000)
  : window_ns_(window_ns), reset_ns_(reset_ns) {}

  // A message stamped `px4_us` (PX4 clock) received at `ros_ns` (ROS clock).
  void observe(uint64_t px4_us, int64_t ros_ns)
  {
    if (px4_us == 0) {return;}
    const int64_t offset = ros_ns - static_cast<int64_t>(px4_us) * 1000;
    if (!samples_.empty() &&
      (std::llabs(offset - samples_.front().second) > reset_ns_ || ros_ns < samples_.back().first))
    {
      samples_.clear();
      ++resets_;
    }
    // Monotonic deque: front is the smallest offset within the window.
    while (!samples_.empty() && samples_.back().second >= offset) {samples_.pop_back();}
    samples_.emplace_back(ros_ns, offset);
    while (samples_.front().first < ros_ns - window_ns_) {samples_.pop_front();}
  }

  bool valid() const {return !samples_.empty();}
  // [ns] ROS time minus PX4 time.
  std::optional<int64_t> offset() const
  {
    if (samples_.empty()) {return std::nullopt;}
    return samples_.front().second;
  }
  // ROS time [ns] of a PX4 timestamp [us], if an offset is known.
  std::optional<int64_t> toRos(uint64_t px4_us) const
  {
    if (samples_.empty() || px4_us == 0) {return std::nullopt;}
    return static_cast<int64_t>(px4_us) * 1000 + samples_.front().second;
  }
  uint64_t resets() const {return resets_;}

private:
  int64_t window_ns_, reset_ns_;
  std::deque<std::pair<int64_t, int64_t>> samples_;  // (received, offset), offsets increasing
  uint64_t resets_{0};
};

}  // namespace px4_autonav

#endif  // DRONE_POSE__PX4_CLOCK_HPP_
