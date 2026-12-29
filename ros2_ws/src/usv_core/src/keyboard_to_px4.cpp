#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <fcntl.h>
#include <geometry_msgs/msg/twist.hpp>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <stdexcept>
#include <string>
#include <termios.h>
#include <thread>
#include <unistd.h>

using namespace std::chrono_literals;

namespace
{
std::atomic<bool> g_shutdown_requested{false};

void signalHandler(int)
{
  g_shutdown_requested.store(true);
}
}  // namespace

class KeyboardToPx4 : public rclcpp::Node
{
public:
  KeyboardToPx4()
  : Node("keyboard_to_px4")
  {
    const std::string boat = declare_parameter<std::string>("boat", "");
    std::string cmd_vel_topic = declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
    if (!boat.empty() && cmd_vel_topic == "/cmd_vel") {
      cmd_vel_topic = "/" + boat + "/cmd_vel";
    }
    topic_ = cmd_vel_topic;
    input_fifo_ = declare_parameter<std::string>("input_fifo", "");

    max_linear_vel_ = declare_parameter<double>("max_linear_vel", 0.60);
    max_reverse_vel_ = declare_parameter<double>("max_reverse_vel", 0.35);
    max_angular_vel_ = declare_parameter<double>("max_angular_vel", 0.60);
    linear_step_ = declare_parameter<double>("linear_step", 0.10);
    angular_step_ = declare_parameter<double>("angular_step", 0.20);
    publish_rate_ = declare_parameter<double>("publish_rate", 20.0);
    turn_hold_timeout_ = declare_parameter<double>("turn_hold_timeout", 0.35);

    validatePositive("max_linear_vel", max_linear_vel_);
    validateNonNegative("max_reverse_vel", max_reverse_vel_);
    validatePositive("max_angular_vel", max_angular_vel_);
    validatePositive("linear_step", linear_step_);
    validatePositive("angular_step", angular_step_);
    validatePositive("publish_rate", publish_rate_);
    validatePositive("turn_hold_timeout", turn_hold_timeout_);

    cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>(topic_, 10);

    last_turn_time_ = std::chrono::steady_clock::now();

    const auto period = std::chrono::milliseconds(
      std::max<int64_t>(1, static_cast<int64_t>(std::llround(1000.0 / publish_rate_))));
    timer_ = create_wall_timer(period, std::bind(&KeyboardToPx4::publishLoop, this));

    if (!setupInput()) {
      throw std::runtime_error(
        input_fifo_.empty() ?
        "Standard input is not an interactive TTY" :
        "Failed to open input FIFO: " + input_fifo_);
    }

    running_.store(true);
    keyboard_thread_ = std::thread(&KeyboardToPx4::keyboardLoop, this);

    RCLCPP_INFO(get_logger(), "Publishing Twist to %s", topic_.c_str());
    std::printf(
      "\nUSV Keyboard Teleop (%s)\n"
      "  [W / Up]     Forward (+%.2f m/s, max %.2f)\n"
      "  [S / Down]   Slow / Reverse (-%.2f m/s, min -%.2f)\n"
      "  [A / Q / <-] Turn left (+%.2f rad/s, max %.2f)\n"
      "  [D / E / ->] Turn right (-%.2f rad/s, max %.2f)\n"
      "  [Space / X]  Stop immediately\n"
      "  [Esc / Ctrl+C] Stop and exit\n\n",
      topic_.c_str(),
      linear_step_, max_linear_vel_,
      linear_step_, max_reverse_vel_,
      angular_step_, max_angular_vel_,
      angular_step_, max_angular_vel_);
    std::fflush(stdout);
    printStatus(0.0, 0.0);
  }

  ~KeyboardToPx4() override
  {
    stop();
  }

  void stop()
  {
    bool expected = true;
    if (running_.compare_exchange_strong(expected, false)) {
      if (keyboard_thread_.joinable()) {
        keyboard_thread_.join();
      }
      restoreInput();
    } else if (keyboard_thread_.joinable()) {
      keyboard_thread_.join();
      restoreInput();
    }
    std::printf("\n");
    std::fflush(stdout);
  }

  void publishZero()
  {
    geometry_msgs::msg::Twist msg{};
    cmd_vel_pub_->publish(msg);
  }

private:
  static void validatePositive(const char * name, double value)
  {
    if (!std::isfinite(value) || value <= 0.0) {
      throw std::invalid_argument(std::string("Parameter must be positive: ") + name);
    }
  }

  static void validateNonNegative(const char * name, double value)
  {
    if (!std::isfinite(value) || value < 0.0) {
      throw std::invalid_argument(std::string("Parameter must be non-negative: ") + name);
    }
  }

  bool setupInput()
  {
    if (!input_fifo_.empty()) {
      input_fd_ = open(input_fifo_.c_str(), O_RDONLY | O_NONBLOCK);
      if (input_fd_ < 0) {
        return false;
      }
      owns_fifo_fd_ = true;
      return true;
    }
    if (!isatty(STDIN_FILENO)) {
      return false;
    }
    if (tcgetattr(STDIN_FILENO, &original_termios_) != 0) {
      return false;
    }
    original_fcntl_ = fcntl(STDIN_FILENO, F_GETFL, 0);
    if (original_fcntl_ < 0) {
      return false;
    }

    struct termios raw = original_termios_;
    raw.c_lflag &= static_cast<tcflag_t>(~(ICANON | ECHO));
    raw.c_iflag &= static_cast<tcflag_t>(~(IXON | ICRNL));
    raw.c_cc[VMIN] = 0;
    raw.c_cc[VTIME] = 0;

    if (tcsetattr(STDIN_FILENO, TCSANOW, &raw) != 0) {
      return false;
    }
    if (fcntl(STDIN_FILENO, F_SETFL, original_fcntl_ | O_NONBLOCK) != 0) {
      tcsetattr(STDIN_FILENO, TCSANOW, &original_termios_);
      return false;
    }
    input_fd_ = STDIN_FILENO;
    terminal_configured_ = true;
    return true;
  }

  void restoreInput()
  {
    if (owns_fifo_fd_) {
      close(input_fd_);
      input_fd_ = STDIN_FILENO;
      owns_fifo_fd_ = false;
    }
    if (!terminal_configured_) {
      return;
    }
    fcntl(STDIN_FILENO, F_SETFL, original_fcntl_);
    tcsetattr(STDIN_FILENO, TCSANOW, &original_termios_);
    terminal_configured_ = false;
  }

  void adjustLinear(double delta)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    double next = target_vx_ + delta;
    // Snap cleanly through 0.0 when changing direction.
    if ((target_vx_ > 0.0 && next < 0.0) || (target_vx_ < 0.0 && next > 0.0) ||
      std::abs(next) < 1e-6)
    {
      next = 0.0;
    }
    target_vx_ = std::clamp(next, -max_reverse_vel_, max_linear_vel_);
    status_dirty_ = true;
  }

  void adjustAngular(double delta)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    const double next = std::clamp(target_wz_ + delta, -max_angular_vel_, max_angular_vel_);
    target_wz_ = (std::abs(next) < 1e-6) ? 0.0 : next;
    last_turn_time_ = std::chrono::steady_clock::now();
    status_dirty_ = true;
  }

  void stopMotion()
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    target_vx_ = 0.0;
    target_wz_ = 0.0;
    status_dirty_ = true;
  }

  void printStatus(double vx, double wz) const
  {
    std::printf(
      "\r[keyboard_to_px4] topic=%s | linear.x=%+5.2f m/s | angular.z=%+5.2f rad/s   ",
      topic_.c_str(), vx, wz);
    std::fflush(stdout);
  }

  void handleKey(char c)
  {
    if (c == '\x03') {  // Ctrl+C in raw/no-echo or ISIG disabled
      stopMotion();
      g_shutdown_requested.store(true);
      return;
    }
    if (c == '\x1b') {
      // Distinguish bare Esc from CSI arrow-key escape sequences (ESC [ A/B/C/D).
      char seq[2]{0, 0};
      const ssize_t n1 = read(input_fd_, &seq[0], 1);
      if (n1 <= 0) {
        stopMotion();
        g_shutdown_requested.store(true);
        return;
      }
      if (seq[0] == '[') {
        const ssize_t n2 = read(input_fd_, &seq[1], 1);
        if (n2 > 0) {
          switch (seq[1]) {
            case 'A': adjustLinear(linear_step_); break;     // Up
            case 'B': adjustLinear(-linear_step_); break;    // Down
            case 'D': adjustAngular(angular_step_); break;   // Left
            case 'C': adjustAngular(-angular_step_); break;  // Right
            default: break;
          }
        }
      }
      return;
    }

    switch (c) {
      case 'w':
      case 'W':
        adjustLinear(linear_step_);
        break;
      case 's':
      case 'S':
        adjustLinear(-linear_step_);
        break;
      case 'a':
      case 'A':
      case 'q':
      case 'Q':
        adjustAngular(angular_step_);
        break;
      case 'd':
      case 'D':
      case 'e':
      case 'E':
        adjustAngular(-angular_step_);
        break;
      case ' ':
      case 'x':
      case 'X':
        stopMotion();
        break;
      default:
        break;
    }
  }

  void keyboardLoop()
  {
    while (running_.load() && !g_shutdown_requested.load()) {
      char c = 0;
      const ssize_t n = read(input_fd_, &c, 1);
      if (n > 0) {
        handleKey(c);
      } else {
        std::this_thread::sleep_for(15ms);
      }
    }
  }

  void publishLoop()
  {
    double vx = 0.0;
    double wz = 0.0;
    bool print = false;

    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (target_wz_ != 0.0) {
        const double idle = std::chrono::duration<double>(
          std::chrono::steady_clock::now() - last_turn_time_).count();
        if (idle >= turn_hold_timeout_) {
          target_wz_ = 0.0;
          status_dirty_ = true;
        }
      }
      vx = target_vx_;
      wz = target_wz_;
      if (status_dirty_) {
        print = true;
        status_dirty_ = false;
      }
    }

    geometry_msgs::msg::Twist msg{};
    msg.linear.x = vx;
    msg.angular.z = wz;
    cmd_vel_pub_->publish(msg);

    if (print) {
      printStatus(vx, wz);
    }
  }

  std::string topic_;
  std::string input_fifo_;
  double max_linear_vel_{0.60};
  double max_reverse_vel_{0.35};
  double max_angular_vel_{0.60};
  double linear_step_{0.10};
  double angular_step_{0.20};
  double publish_rate_{20.0};
  double turn_hold_timeout_{0.35};

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::mutex state_mutex_;
  double target_vx_{0.0};
  double target_wz_{0.0};
  bool status_dirty_{false};
  std::chrono::steady_clock::time_point last_turn_time_{};

  std::atomic<bool> running_{false};
  std::thread keyboard_thread_;
  struct termios original_termios_{};
  int original_fcntl_{0};
  int input_fd_{STDIN_FILENO};
  bool owns_fifo_fd_{false};
  bool terminal_configured_{false};
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, signalHandler);
  std::signal(SIGTERM, signalHandler);

  int exit_code = 0;
  try {
    auto node = std::make_shared<KeyboardToPx4>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    while (rclcpp::ok() && !g_shutdown_requested.load()) {
      executor.spin_once(50ms);
    }
    node->stop();
    if (rclcpp::ok()) {
      node->publishZero();
    }
    executor.remove_node(node);
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(rclcpp::get_logger("keyboard_to_px4"), "%s", ex.what());
    exit_code = 1;
  }

  rclcpp::shutdown();
  return exit_code;
}
