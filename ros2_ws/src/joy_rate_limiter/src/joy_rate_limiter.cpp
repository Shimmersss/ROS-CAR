// joy_raw -> joy at no more than max_rate_hz.
//
// A noisy stick makes joy_node publish every SDL event (over 1000 Hz on the car on 2026-12-11),
// which kept the Python teleop busy on a whole CPU core. Button and D-pad changes pass at once so
// STOP/ESTOP never wait; other messages are merged and the newest one is sent on the next slot.
// Message stamps are untouched and nothing is repeated: when joy_raw stops, joy stops too.
#include <chrono>
#include <memory>
#include <stdexcept>
#include <utility>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"

using sensor_msgs::msg::Joy;
using SteadyClock = std::chrono::steady_clock;

class JoyRateLimiter : public rclcpp::Node
{
public:
  JoyRateLimiter() : Node("joy_rate_limiter")
  {
    const double rate = declare_parameter("max_rate_hz", 50.0);
    if (!(rate >= 20.0 && rate <= 200.0)) {
      throw std::invalid_argument("max_rate_hz must be within [20, 200]");
    }
    period_ = std::chrono::duration_cast<SteadyClock::duration>(
      std::chrono::duration<double>(1.0 / rate));
    pub_ = create_publisher<Joy>("joy", 10);
    sub_ = create_subscription<Joy>(
      "joy_raw", 10, [this](Joy::UniquePtr message) {on_joy(std::move(message));});
    timer_ = create_wall_timer(period_, [this]() {if (pending_) {send(std::move(pending_));}});
  }

private:
  // joy_node appends the D-pad (always exactly -1, 0 or 1) as the last two axes.
  static bool discrete_change(const Joy & a, const Joy & b)
  {
    if (a.buttons != b.buttons || a.axes.size() != b.axes.size()) {return true;}
    for (size_t i = a.axes.size() >= 2 ? a.axes.size() - 2 : 0; i < a.axes.size(); ++i) {
      if (a.axes[i] != b.axes[i]) {return true;}
    }
    return false;
  }

  void on_joy(Joy::UniquePtr message)
  {
    if (!last_ || discrete_change(*message, *last_) || SteadyClock::now() - sent_at_ >= period_) {
      send(std::move(message));
    } else {
      pending_ = std::move(message);
    }
  }

  void send(Joy::UniquePtr message)
  {
    pending_.reset();
    pub_->publish(*message);
    last_ = std::move(message);
    sent_at_ = SteadyClock::now();
  }

  SteadyClock::duration period_;
  SteadyClock::time_point sent_at_;
  Joy::UniquePtr last_, pending_;
  rclcpp::Publisher<Joy>::SharedPtr pub_;
  rclcpp::Subscription<Joy>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<JoyRateLimiter>());
  rclcpp::shutdown();
  return 0;
}
