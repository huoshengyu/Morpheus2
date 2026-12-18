// ---------------------------------------------------------------------------
// Morpheus2: ROS2 control and feedback for manual teleoperation research
// Copyright (C) 2026 Brian Huo
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.
// ---------------------------------------------------------------------------

#include <rclcpp/rclcpp.hpp>
#include <moveit_msgs/msg/contact_information.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "morpheus_haptics/band_haptics.hpp"

#include <fcntl.h>      // File control (open)
#include <termios.h>    // Terminal control
#include <unistd.h>     // Write, close
#include <errno.h>      // Error number
#include <string.h>     // String operations
#include <iostream>
#include <iomanip>
#include <map>
#include <mutex>
#include <cmath>
#include <set>
#include <sstream>
#include <string>
#include <sys/ioctl.h>

using namespace std::chrono_literals;

class SerialCollisionSender : public rclcpp::Node
{
public:
    rclcpp::Subscription<moveit_msgs::msg::ContactInformation>::SharedPtr collision_sub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;

    int serial_port_{-1};
    bool mock_mode_{false};
    std::string port_name_{"/dev/arduino"};
    int baud_rate_{115200};
    std::string arm_type_{"vx300s"};
    std::string protocol_{"sleeve"};
    double threshold_distance_{0.07};
    bool filter_sleep_state_{true};
    morpheus_haptics::BandHapticsConfig band_cfg_;

    std::map<std::string, double> current_joint_state_;
    std::mutex joint_state_mutex_;

    rclcpp::TimerBase::SharedPtr watchdog_timer_;
    int64_t watchdog_timeout_ms_{250};
    std::chrono::steady_clock::time_point last_contact_steady_{std::chrono::steady_clock::now()};
    std::mutex io_mutex_;
    bool is_active_{false};

    // Trossen VX300s sleep posture definition (aligned with vx300s.srdf.xacro Sleep pose)
    const std::map<std::string, double> trossen_sleep_state_ = {
        {"elbow", 1.55}, {"forearm_roll", 0.0},
        {"shoulder", -1.76}, {"waist", 0.0},
        {"wrist_angle", 0.8}, {"wrist_rotate", 0.0}
    };

    // Universal Robots (UR5e) sleep / home postures (aligned with SRDF home/up poses)
    const std::map<std::string, double> ur_sleep_state_ = {
        {"elbow_joint", 1.5707},
        {"shoulder_lift_joint", -1.5707},
        {"shoulder_pan_joint", 0.0},
        {"wrist_1_joint", -1.5707},
        {"wrist_2_joint", -1.5707},
        {"wrist_3_joint", 3.1415}
    };

    const std::map<std::string, double> ur_up_state_ = {
        {"elbow_joint", 0.0},
        {"shoulder_lift_joint", -1.5707},
        {"shoulder_pan_joint", 0.0},
        {"wrist_1_joint", -1.5707},
        {"wrist_2_joint", 0.0},
        {"wrist_3_joint", 0.0}
    };

    SerialCollisionSender() : Node("serial_collision_sender")
    {
        this->declare_parameter("serial_port", std::string("/dev/arduino"));
        this->declare_parameter("baud_rate", 115200);
        this->declare_parameter("mock_mode", false);
        this->declare_parameter("arm_type", std::string("vx300s"));
        this->declare_parameter("protocol", std::string("sleeve"));
        this->declare_parameter("contact_topic", std::string("collision/yaw/contact"));
        this->declare_parameter("joint_state_topic", std::string("joint_states"));
        this->declare_parameter("threshold_distance", 0.07);
        this->declare_parameter("filter_sleep_state", true);
        this->declare_parameter("full_strength_distance", 0.01);
        this->declare_parameter("min_pulse_freq_hz", 2.0);
        this->declare_parameter("max_pulse_freq_hz", 12.0);
        this->declare_parameter("max_duty_pct", 75);
        this->declare_parameter("min_on_time_ms", 20.0);
        this->declare_parameter("min_duty_threshold_pct", 8);
        this->declare_parameter("direction_exponent", 1.0);
        this->declare_parameter("min_radial_norm", 0.05);
        this->declare_parameter("silent_on_axial", false);
        this->declare_parameter("axial_fallback_duty_pct", 50);
        this->declare_parameter("group_angle_offsets_deg", std::vector<double>{0.0, 0.0, 0.0});
        this->declare_parameter("watchdog_timeout_ms", 250);

        port_name_ = this->get_parameter("serial_port").as_string();
        baud_rate_ = this->get_parameter("baud_rate").as_int();
        mock_mode_ = this->get_parameter("mock_mode").as_bool();
        arm_type_ = this->get_parameter("arm_type").as_string();
        protocol_ = this->get_parameter("protocol").as_string();
        std::string contact_topic = this->get_parameter("contact_topic").as_string();
        std::string joint_state_topic = this->get_parameter("joint_state_topic").as_string();
        threshold_distance_ = this->get_parameter("threshold_distance").as_double();
        filter_sleep_state_ = this->get_parameter("filter_sleep_state").as_bool();

        band_cfg_.threshold_distance = threshold_distance_;
        band_cfg_.full_strength_distance = this->get_parameter("full_strength_distance").as_double();
        band_cfg_.min_pulse_freq_hz = this->get_parameter("min_pulse_freq_hz").as_double();
        band_cfg_.max_pulse_freq_hz = this->get_parameter("max_pulse_freq_hz").as_double();
        band_cfg_.max_duty_pct = static_cast<int>(this->get_parameter("max_duty_pct").as_int());
        band_cfg_.min_on_time_ms = this->get_parameter("min_on_time_ms").as_double();
        band_cfg_.min_duty_threshold_pct = static_cast<int>(this->get_parameter("min_duty_threshold_pct").as_int());
        band_cfg_.direction_exponent = this->get_parameter("direction_exponent").as_double();
        band_cfg_.min_radial_norm = this->get_parameter("min_radial_norm").as_double();
        band_cfg_.silent_on_axial = this->get_parameter("silent_on_axial").as_bool();
        band_cfg_.axial_fallback_duty_pct = static_cast<int>(this->get_parameter("axial_fallback_duty_pct").as_int());
        watchdog_timeout_ms_ = std::max<int64_t>(50, this->get_parameter("watchdog_timeout_ms").as_int());
        auto offsets = this->get_parameter("group_angle_offsets_deg").as_double_array();
        for (size_t i = 0; i < std::min<size_t>(3, offsets.size()); ++i)
        {
            band_cfg_.group_angle_offsets_deg[i] = offsets[i];
        }

        if (!mock_mode_)
        {
            initSerialPort();
        }
        else
        {
            RCLCPP_INFO(this->get_logger(), "Running SerialCollisionSender in MOCK mode (no hardware required)");
        }

        collision_sub_ = this->create_subscription<moveit_msgs::msg::ContactInformation>(
            contact_topic, 10,
            std::bind(&SerialCollisionSender::collisionCallback, this, std::placeholders::_1));

        joint_state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
            joint_state_topic, 10,
            std::bind(&SerialCollisionSender::jointStateCallback, this, std::placeholders::_1));

        watchdog_timer_ = this->create_wall_timer(
            50ms, std::bind(&SerialCollisionSender::watchdogCheck, this));

        RCLCPP_INFO(this->get_logger(),
                    "SerialCollisionSender initialized for arm_type: '%s' (protocol: '%s'), subscribing to contact: '%s', joints: '%s'",
                    arm_type_.c_str(), protocol_.c_str(), contact_topic.c_str(), joint_state_topic.c_str());
    }

    ~SerialCollisionSender() override
    {
        std::lock_guard<std::mutex> lock(io_mutex_);
        if (is_active_ && !mock_mode_ && serial_port_ >= 0)
        {
            const std::string stop_msg = isBandProtocol() ? "<M:0>\n" : "0\n";
            writeSerialBytes(stop_msg);
        }
        is_active_ = false;
        if (serial_port_ >= 0)
        {
            close(serial_port_);
            serial_port_ = -1;
        }
    }

private:
    void initSerialPort()
    {
        serial_port_ = open(port_name_.c_str(), O_RDWR | O_NOCTTY | O_SYNC | O_NONBLOCK);
        if (serial_port_ < 0)
        {
            RCLCPP_WARN(this->get_logger(), "Unable to open serial port %s (%s). Falling back to MOCK mode.",
                        port_name_.c_str(), strerror(errno));
            mock_mode_ = true;
            return;
        }

        struct termios tty;
        memset(&tty, 0, sizeof(tty));
        if (tcgetattr(serial_port_, &tty) != 0)
        {
            RCLCPP_WARN(this->get_logger(), "tcgetattr failed (%s). Falling back to MOCK mode.", strerror(errno));
            close(serial_port_);
            serial_port_ = -1;
            mock_mode_ = true;
            return;
        }

        // Configure serial port for 8N1 @ 115200 baud
        tty.c_cflag &= ~PARENB;
        tty.c_cflag &= ~CSTOPB;
        tty.c_cflag &= ~CSIZE;
        tty.c_cflag |= CS8;
        tty.c_cflag &= ~CRTSCTS;
        tty.c_cflag |= CREAD | CLOCAL;

        tty.c_lflag &= ~ICANON;
        tty.c_lflag &= ~ECHO;
        tty.c_lflag &= ~ECHOE;
        tty.c_lflag &= ~ECHONL;
        tty.c_lflag &= ~ISIG;

        tty.c_iflag &= ~(IXON | IXOFF | IXANY);
        tty.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL);

        tty.c_oflag &= ~OPOST;
        tty.c_oflag &= ~ONLCR;

        tty.c_cc[VTIME] = 10;
        tty.c_cc[VMIN] = 0;

        speed_t speed = B115200;
        if (baud_rate_ == 9600) speed = B9600;
        else if (baud_rate_ == 19200) speed = B19200;
        else if (baud_rate_ == 38400) speed = B38400;
        else if (baud_rate_ == 57600) speed = B57600;
        else if (baud_rate_ == 115200) speed = B115200;
        else if (baud_rate_ == 230400) speed = B230400;
        else
        {
            RCLCPP_WARN(this->get_logger(), "Unsupported baud rate %d; defaulting to 115200.", baud_rate_);
            baud_rate_ = 115200;
        }

        cfsetispeed(&tty, speed);
        cfsetospeed(&tty, speed);

        if (tcsetattr(serial_port_, TCSANOW, &tty) != 0)
        {
            RCLCPP_WARN(this->get_logger(), "tcsetattr failed (%s). Falling back to MOCK mode.", strerror(errno));
            close(serial_port_);
            serial_port_ = -1;
            mock_mode_ = true;
            return;
        }

        // Toggle DTR to reset Arduino and allow bootloader to settle
        int flags = 0;
        if (ioctl(serial_port_, TIOCMGET, &flags) == 0)
        {
            flags &= ~TIOCM_DTR;
            ioctl(serial_port_, TIOCMSET, &flags);
            usleep(100000);
            flags |= TIOCM_DTR;
            ioctl(serial_port_, TIOCMSET, &flags);
            usleep(1500000);
        }
        else
        {
            RCLCPP_WARN(this->get_logger(), "ioctl(TIOCMGET) failed (%s); skipping DTR reset", strerror(errno));
        }

        tcflush(serial_port_, TCIFLUSH);
        RCLCPP_INFO(this->get_logger(), "Serial port %s opened successfully at %d baud", port_name_.c_str(), baud_rate_);
    }

    bool isBandProtocol() const
    {
        return protocol_ == "band" || protocol_ == "vibro_band";
    }

    std::string makeSleeveSerialMessage(char link_id, float x_dist, float y_dist, float z_dist)
    {
        std::ostringstream ss;
        // morpheus_haptic_driver.ino protocol: mode,x_dist,y_dist,z_dist\n
        ss << link_id << ","
           << std::fixed << std::setprecision(3) << x_dist << ","
           << std::fixed << std::setprecision(3) << y_dist << ","
           << std::fixed << std::setprecision(3) << z_dist << "\n";
        return ss.str();
    }

    bool writeSerialBytes(const std::string& payload)
    {
        size_t total_written = 0;
        const int max_attempts = 20;
        int attempts = 0;
        while (total_written < payload.size() && attempts < max_attempts)
        {
            ssize_t n = write(serial_port_, payload.data() + total_written, payload.size() - total_written);
            if (n > 0)
            {
                total_written += static_cast<size_t>(n);
                attempts = 0;
            }
            else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR))
            {
                attempts++;
                usleep(500);
            }
            else
            {
                return false;
            }
        }
        return total_written == payload.size();
    }

    void sendStopCommandLocked()
    {
        if (!is_active_)
        {
            return;
        }

        std::string stop_msg = isBandProtocol() ? "<M:0>\n" : "0\n";

        if (!mock_mode_ && serial_port_ >= 0)
        {
            if (!writeSerialBytes(stop_msg))
            {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                                     "Failed to write stop command to serial port; keeping active for retry");
                return;
            }
        }
        else
        {
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                                 "[MOCK HAPTICS] Stop command sent: %s",
                                 stop_msg.substr(0, stop_msg.size() - 1).c_str());
        }
        is_active_ = false;
    }

    void watchdogCheck()
    {
        std::lock_guard<std::mutex> lock(io_mutex_);
        const auto elapsed = std::chrono::steady_clock::now() - last_contact_steady_;
        if (is_active_ && elapsed > std::chrono::milliseconds(watchdog_timeout_ms_))
        {
            sendStopCommandLocked();
        }
    }

    char classifyLink(const std::string& link1, const std::string& link2)
    {
        auto classify_single = [](const std::string& link, char& out) -> bool {
            auto has = [&](const std::string& pattern) {
                return link.find(pattern) != std::string::npos;
            };
            if (has("gripper") || has("tool0") || has("wrist_3") || has("ee_gripper") ||
                has("finger") || has("robotiq") || has("onrobot") || has("rg2") || has("rg6"))
            {
                out = '1';
                return true;
            }
            if (has("lower_forearm") || has("wrist_link") || has("wrist_1") || has("wrist_2") || has("forearm_roll"))
            {
                out = '2';
                return true;
            }
            if (has("upper_forearm") || has("forearm") || has("upper_arm") || has("elbow"))
            {
                out = '3';
                return true;
            }
            if (has("shoulder") || has("base_link") || has("waist"))
            {
                out = '4';
                return true;
            }
            return false;
        };

        char out = '1';
        if (classify_single(link1, out) || classify_single(link2, out))
        {
            return out;
        }
        return '1';
    }

    void jointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(joint_state_mutex_);
        const size_t count = std::min(msg->name.size(), msg->position.size());
        for (size_t i = 0; i < count; ++i)
        {
            current_joint_state_[msg->name[i]] = msg->position[i];
        }
    }

    bool isInSleepState()
    {
        if (!filter_sleep_state_)
        {
            return false;
        }

        std::lock_guard<std::mutex> lock(joint_state_mutex_);
        if (current_joint_state_.empty())
        {
            return false;
        }

        auto find_joint_value = [&](const std::string& joint_name, double& value) -> bool {
            auto exact = current_joint_state_.find(joint_name);
            if (exact != current_joint_state_.end())
            {
                value = exact->second;
                return true;
            }
            const std::string suffix = "/" + joint_name;
            for (const auto& entry : current_joint_state_)
            {
                if (entry.first.size() > joint_name.size())
                {
                    if (entry.first.size() >= suffix.size() &&
                        entry.first.compare(entry.first.size() - suffix.size(), suffix.size(), suffix) == 0)
                    {
                        value = entry.second;
                        return true;
                    }
                    // Also handle tf_prefix_<joint_name>
                    if (entry.first.compare(entry.first.size() - joint_name.size(), joint_name.size(), joint_name) == 0 &&
                        entry.first[entry.first.size() - joint_name.size() - 1] == '_')
                    {
                        value = entry.second;
                        return true;
                    }
                }
            }
            return false;
        };

        // Check Trossen sleep posture
        if (arm_type_.find("vx") != std::string::npos || arm_type_.find("wx") != std::string::npos || arm_type_.find("rx") != std::string::npos)
        {
            const double tol = 0.10;
            for (const auto& kv : trossen_sleep_state_)
            {
                double val = 0.0;
                if (!find_joint_value(kv.first, val) || std::fabs(val - kv.second) > tol)
                {
                    return false;
                }
            }
            return true;
        }

        // Check Universal Robots (UR5e) sleep / home postures
        if (arm_type_.find("ur") != std::string::npos)
        {
            const double tol = 0.15;
            auto matches_pose = [&](const std::map<std::string, double>& pose) {
                for (const auto& kv : pose)
                {
                    double val = 0.0;
                    if (!find_joint_value(kv.first, val) || std::fabs(val - kv.second) > tol)
                    {
                        return false;
                    }
                }
                return true;
            };

            return matches_pose(ur_sleep_state_) || matches_pose(ur_up_state_);
        }

        return false;
    }

    void collisionCallback(const moveit_msgs::msg::ContactInformation& msg)
    {
        if (isInSleepState())
        {
            std::lock_guard<std::mutex> lock(io_mutex_);
            if (is_active_)
            {
                sendStopCommandLocked();
            }
            RCLCPP_DEBUG_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Robot in sleep pose: suppressing haptic feedback");
            return;
        }

        std::string link1 = msg.contact_body_1;
        std::string link2 = msg.contact_body_2;

        if (msg.depth <= threshold_distance_)
        {
            std::string full_msg;
            if (isBandProtocol())
            {
                const char group_char = morpheus_haptics::classifyBandLink(link1, link2);
                const auto cmd = morpheus_haptics::computeBandCommand(
                    group_char, msg.depth, msg.normal.x, msg.normal.y, msg.normal.z, band_cfg_);
                if (!cmd.active)
                {
                    std::lock_guard<std::mutex> lock(io_mutex_);
                    sendStopCommandLocked();
                    return;
                }
                full_msg = morpheus_haptics::formatBandSerialMessage(cmd);
            }
            else
            {
                char send_char = classifyLink(link1, link2);
                // Keep directional magnitude inside [0.01, 0.07]m matching morpheus_haptic_driver.ino bounds
                float effective_depth = std::clamp(static_cast<float>(msg.depth), 0.01f, 0.07f);
                float distancex = static_cast<float>(msg.normal.x) * effective_depth;
                float distancey = static_cast<float>(msg.normal.y) * effective_depth;
                float distancez = static_cast<float>(msg.normal.z) * effective_depth;
                full_msg = makeSleeveSerialMessage(send_char, distancex, distancey, distancez);
            }

            std::lock_guard<std::mutex> lock(io_mutex_);
            if (!mock_mode_ && serial_port_ >= 0)
            {
                if (!writeSerialBytes(full_msg))
                {
                    const int saved_errno = errno;
                    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                                         "Serial write incomplete or failed (%s)", strerror(saved_errno));
                    return;
                }
            }
            else
            {
                RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                                     "[MOCK HAPTICS] Contact: link1=%s link2=%s depth=%.3fm -> Msg: %s",
                                     link1.c_str(), link2.c_str(), msg.depth,
                                     full_msg.substr(0, full_msg.size() - 1).c_str());
            }
            last_contact_steady_ = std::chrono::steady_clock::now();
            is_active_ = true;
        }
        else
        {
            std::lock_guard<std::mutex> lock(io_mutex_);
            sendStopCommandLocked();
        }
    }
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<SerialCollisionSender>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
