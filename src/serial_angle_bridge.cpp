#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <stdexcept>
#include <string>

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/int16.hpp"
#include "std_msgs/msg/string.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"

#include "nodding_lidar/geometry.hpp"
#include "nodding_lidar/mower_state.hpp"

/**
 * @brief Unoの角度と草刈り状態をROSへ配信する。
 * @details forward_mower_commandsがtrueなら、ROS指令に対応したUnoへ指令も送る。
 * 転送モードではROS指令が500 ms途絶えると0を送信する。
 * 状態のstampはPC受信時刻。PWM設定値は回転・電流の計測値ではない。
 */
class SerialAngleBridge : public rclcpp::Node
{
public:
  /** @brief シリアルとROS入出力を初期化する。開けない場合は例外を送出する。 */
  SerialAngleBridge()
  : Node("serial_angle_bridge")
  {
    serial_port_ = declare_parameter<std::string>("serial_port", "/dev/ttyACM0");
    state_topic_ = declare_parameter<std::string>("state_topic", "/servo_state");
    joint_name_ = declare_parameter<std::string>("joint_name", "nodding_joint");
    center_angle_deg_ = declare_parameter<double>("center_angle_deg", 90.0);
    declare_parameter<double>("arduino_center_deg", 0.0);
    declare_parameter<double>("arduino_sweep_amplitude_deg", 0.0);
    declare_parameter<double>("arduino_sweep_period_s", 0.0);
    declare_parameter<bool>("arduino_servo_held", false);
    declare_parameter<double>("arduino_requested_amplitude_deg", 0.0);
    declare_parameter<bool>("arduino_sweep_saved", false);
    angle_sign_ = declare_parameter<double>("angle_sign", 1.0);
    if (!std::isfinite(center_angle_deg_) || !std::isfinite(angle_sign_) || angle_sign_ == 0.0) {
      throw std::invalid_argument("center_angle_deg must be finite and angle_sign must be nonzero");
    }

    fd_ = open(serial_port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
      throw std::runtime_error(
              "Cannot open servo serial port " + serial_port_ + ": " + std::strerror(errno));
    }

    termios settings{};
    if (tcgetattr(fd_, &settings) != 0) {
      const std::string error = std::strerror(errno);
      close(fd_);
      fd_ = -1;
      throw std::runtime_error("Cannot read serial settings: " + error);
    }
    cfmakeraw(&settings);
    cfsetispeed(&settings, B115200);
    cfsetospeed(&settings, B115200);
    settings.c_cflag |= CLOCAL | CREAD;
    settings.c_cc[VMIN] = 0;
    settings.c_cc[VTIME] = 0;
    settings.c_cflag &= ~CSTOPB;
#ifdef CRTSCTS
    settings.c_cflag &= ~CRTSCTS;
#endif
    if (tcsetattr(fd_, TCSANOW, &settings) != 0) {
      const std::string error = std::strerror(errno);
      close(fd_);
      fd_ = -1;
      throw std::runtime_error("Cannot configure serial port: " + error);
    }
    if (declare_parameter<bool>("forward_mower_commands", false)) {
      mower_subscription_ = create_subscription<std_msgs::msg::Int16>(
        "/md10c/cmd_pwm", rclcpp::QoS(1).durability_volatile(),
        [this](std_msgs::msg::Int16::ConstSharedPtr msg) {
          mower_command_ = msg->data < 0 ? 0 : (msg->data > 255 ? 255 : msg->data);
          mower_command_time_ = std::chrono::steady_clock::now();
        });
      mower_timer_ = create_wall_timer(
        std::chrono::milliseconds(50), [this]() { send_mower_command(); });
    }

    servo_command_subscription_ = create_subscription<std_msgs::msg::String>(
      "/servo_calibration/command", rclcpp::QoS(10).durability_volatile(),
      [this](std_msgs::msg::String::ConstSharedPtr msg) {
        int center = 0;
        char trailing = '\0';
        const bool save_center =
          msg->data.size() <= 8 &&
          std::sscanf(msg->data.c_str(), "ZERO %d%c", &center, &trailing) == 1 &&
          center > 70 && center < 110;
        int amplitude = 0;
        int period = 0;
        const bool save_sweep =
          msg->data.size() <= 12 &&
          std::sscanf(msg->data.c_str(), "SWEEP %2d %3d%c", &amplitude, &period, &trailing) == 2 &&
          amplitude >= 1 && amplitude <= 20 && period >= 10 && period <= 100;
        if (!save_center && !save_sweep && msg->data != "HOLD" && msg->data != "JOG 1" && msg->data != "JOG -1" &&
          msg->data != "RESUME") {
          RCLCPP_WARN(get_logger(), "Invalid servo calibration command");
          return;
        }
        if (fd_ < 0) return;
        const std::string command = "S " + msg->data + "\n";
        if (write(fd_, command.data(), command.size()) != static_cast<ssize_t>(command.size())) {
          RCLCPP_ERROR(get_logger(), "Servo serial write incomplete; closing port. Restart bridge.");
          close(fd_);
          fd_ = -1;
        }
      });

    publisher_ = create_publisher<sensor_msgs::msg::JointState>(state_topic_, 10);
    mower_publisher_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "/md10c/state", 10);
    timer_ = create_wall_timer(
      std::chrono::milliseconds(5), std::bind(&SerialAngleBridge::read_serial, this));
    RCLCPP_INFO(
      get_logger(), "Reading estimated servo angle from %s at 115200 baud",
      serial_port_.c_str());
  }

  ~SerialAngleBridge() override
  {
    if (fd_ >= 0) {
      if (mower_timer_) {
        (void)write(fd_, "0\n", 2);
      }
      close(fd_);
    }
  }

private:
  // ROS指令の時刻は単調時計で管理し、シミュレーション時刻の停止に依存させない。
  void send_mower_command()
  {
    if (fd_ < 0) {
      return;
    }
    const bool expired = std::chrono::steady_clock::now() - mower_command_time_ >=
      std::chrono::milliseconds(500);
    const std::string command = std::to_string(expired ? 0 : mower_command_) + "\n";
    const ssize_t count = write(fd_, command.data(), command.size());
    if (count != static_cast<ssize_t>(command.size())) {
      // 部分行の後に別の数値を連結しない。復旧は再起動、停止はUno側の期限に委ねる。
      RCLCPP_ERROR(get_logger(), "Mower serial write incomplete; closing port. Restart bridge.");
      close(fd_);
      fd_ = -1;
    }
  }

  void parse_line(const std::string & line)
  {
    if (line.rfind("S,", 0) == 0) {
      int amplitude = 0;
      int period = 0;
      int held = 0;
      int requested = 0;
      int saved = 0;
      char trailing = '\0';
      if (line.size() <= 15 &&
        std::sscanf(
          line.c_str(), "S,%2d,%3d,%1d,%2d,%1d%c",
          &amplitude, &period, &held, &requested, &saved, &trailing) == 5 &&
        amplitude >= 1 && amplitude <= 20 && period >= 10 && period <= 100 &&
        (held == 0 || held == 1) && requested >= amplitude && requested <= 20 &&
        (saved == 0 || saved == 1))
      {
        if (amplitude != sweep_amplitude_ || period != sweep_period_ || held != servo_held_ ||
          requested != requested_amplitude_ || saved != sweep_saved_) {
          set_parameters_atomically({
            rclcpp::Parameter("arduino_sweep_amplitude_deg", static_cast<double>(amplitude)),
            rclcpp::Parameter("arduino_sweep_period_s", period / 10.0),
            rclcpp::Parameter("arduino_servo_held", held == 1),
            rclcpp::Parameter("arduino_requested_amplitude_deg", static_cast<double>(requested)),
            rclcpp::Parameter("arduino_sweep_saved", saved == 1)});
          sweep_amplitude_ = amplitude;
          sweep_period_ = period;
          servo_held_ = held;
          requested_amplitude_ = requested;
          sweep_saved_ = saved;
        }
      }
      return;
    }
    if (line.rfind("M,", 0) == 0 || line.rfind("P,", 0) == 0) {
      nodding_lidar::MowerState mower{};
      if (!nodding_lidar::parse_mower_state(line, mower)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Invalid mower state CSV");
        return;
      }
      diagnostic_msgs::msg::DiagnosticArray report;
      report.header.stamp = now();
      diagnostic_msgs::msg::DiagnosticStatus status;
      status.name = "md10c/output";
      status.hardware_id = serial_port_;
      status.level = (mower.command_timed_out || mower.waiting_for_minimum) ?
        diagnostic_msgs::msg::DiagnosticStatus::WARN : diagnostic_msgs::msg::DiagnosticStatus::OK;
      if (mower.waiting_for_minimum) {
        status.message = "Turn the potentiometer to minimum";
      } else {
        status.message = mower.command_timed_out ? "Command timed out" : "Output settings";
      }
      const auto add = [&status](const char * key, unsigned long value) {
          diagnostic_msgs::msg::KeyValue item;
          item.key = key;
          item.value = std::to_string(value);
          status.values.push_back(item);
        };
      add("device_time_ms", mower.device_time_ms);
      add("command", mower.command);
      add("volume_adc", mower.volume_adc);
      add("volume_pwm_limit", mower.volume_pwm_limit);
      add("applied_pwm", mower.applied_pwm);
      add("command_timed_out", mower.command_timed_out);
      add("waiting_for_minimum", mower.waiting_for_minimum);
      diagnostic_msgs::msg::KeyValue source;
      source.key = "control_source";
      source.value = mower.potentiometer_control ? "potentiometer" : "ros";
      status.values.push_back(source);
      report.status.push_back(status);
      mower_publisher_->publish(report);
      return;
    }
    unsigned long device_time_ms = 0;
    double angle_deg = 0.0;
    double velocity_deg_s = 0.0;
    int saved_center = 0;
    int parsed_end = 0;
    const int fields = std::sscanf(
      line.c_str(), "%lu,%lf,%lf%n", &device_time_ms, &angle_deg, &velocity_deg_s, &parsed_end);
    const std::string suffix = line.substr(parsed_end);
    char trailing = '\0';
    const bool valid_center = suffix.empty() ||
      (suffix.size() <= 4 && std::sscanf(suffix.c_str(), ",%d%c", &saved_center, &trailing) == 1 &&
      (saved_center == 0 || (saved_center > 70 && saved_center < 110)));
    if (fields != 3 || !valid_center || !std::isfinite(angle_deg) ||
      angle_deg < 0.0 || angle_deg > 180.0 || !std::isfinite(velocity_deg_s))
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Ignoring invalid servo CSV line (expected timestamp,angle,angular_velocity[,saved_center]): '%s'",
        line.c_str());
      return;
    }
    (void)device_time_ms;

    // EEPROM読出し値をHMIに公開し、3列CSVと未校正のUnoは起動時設定を使う。
    if (saved_center != arduino_center_deg_) {
      arduino_center_deg_ = saved_center;
      set_parameter(rclcpp::Parameter("arduino_center_deg", static_cast<double>(saved_center)));
    }
    const double center = saved_center == 0 ? center_angle_deg_ : saved_center;

    sensor_msgs::msg::JointState state;
    state.header.stamp = now();
    state.name = {joint_name_};
    state.position = {
      angle_sign_ * (angle_deg - center) *
      nodding_lidar::kPi / 180.0};
    state.velocity = {
      angle_sign_ * velocity_deg_s * nodding_lidar::kPi / 180.0};
    publisher_->publish(state);
  }

  void read_serial()
  {
    if (fd_ < 0) {
      return;
    }
    char bytes[128];
    // 一度に最大1024 byteとし、受信が続いても他のROSコールバックへ処理を返す。
    for (int batch = 0; batch < 8; ++batch) {
      const ssize_t count = read(fd_, bytes, sizeof(bytes));
      if (count < 0) {
        if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
          RCLCPP_ERROR_THROTTLE(
            get_logger(), *get_clock(), 2000, "Serial read failed: %s", std::strerror(errno));
        }
        return;
      }
      if (count == 0) {
        return;
      }

      for (ssize_t i = 0; i < count; ++i) {
        const char c = bytes[i];
        if (c == '\n') {
          if (!discard_line_ && !line_.empty()) {
            parse_line(line_);
          }
          line_.clear();
          discard_line_ = false;
        } else if (!discard_line_ && c != '\r') {
          if (line_.size() < 127) {
            line_ += c;
          } else {
            line_.clear();
            discard_line_ = true;
          }
        }
      }
    }
  }

  int mower_command_{0};
  std::chrono::steady_clock::time_point mower_command_time_{};
  rclcpp::Subscription<std_msgs::msg::Int16>::SharedPtr mower_subscription_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr servo_command_subscription_;
  rclcpp::TimerBase::SharedPtr mower_timer_;
  int fd_{-1};
  bool discard_line_{false};
  int arduino_center_deg_{0};
  int sweep_amplitude_{0};
  int sweep_period_{0};
  int servo_held_{0};
  int requested_amplitude_{0};
  int sweep_saved_{0};
  double center_angle_deg_{90.0};
  double angle_sign_{1.0};
  std::string serial_port_;
  std::string state_topic_;
  std::string joint_name_;
  std::string line_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr publisher_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr mower_publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    rclcpp::spin(std::make_shared<SerialAngleBridge>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("serial_angle_bridge"), "%s", e.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
