#ifndef AUTOPILOT_INTERFACE__BETAFLIGHT_INTERFACE_HPP_
#define AUTOPILOT_INTERFACE__BETAFLIGHT_INTERFACE_HPP_

#include <fcntl.h>
#include <netdb.h>
#include <netinet/tcp.h>
#include <signal.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <stdexcept>
#include <string>
#include <vector>

#include <GeographicLib/LocalCartesian.hpp>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "autopilot_interface_msgs/action/land.hpp"
#include "autopilot_interface_msgs/action/offboard.hpp"
#include "autopilot_interface_msgs/action/takeoff.hpp"
#include "autopilot_interface_msgs/msg/offboard_flag.hpp"
#include "autopilot_interface_msgs/srv/set_speed.hpp"
#include "autopilot_interface_msgs/srv/set_reposition.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "betaflight_stick_constants.hpp"

using namespace std::chrono_literals;
using Takeoff = autopilot_interface_msgs::action::Takeoff;
using Land = autopilot_interface_msgs::action::Land;
using Offboard = autopilot_interface_msgs::action::Offboard;
using SetSpeed = autopilot_interface_msgs::srv::SetSpeed;
using SetReposition = autopilot_interface_msgs::srv::SetReposition;
template <typename ActionT> using GoalHandle = std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>>;

enum : uint8_t { // MSP v1 commands
    MSP_RAW_IMU = 102,
    MSP_RAW_GPS = 106,
    MSP_ATTITUDE = 108,
    MSP_GPS_RESCUE = 135,
    MSP_STATUS_EX = 150,
    MSP_SET_RAW_RC = 200,
    MSP_MULTIPLE_MSP = 230,
};
constexpr uint16_t MSP2_POSITION_ESTIMATE = 0x3012; // MSP v2, added by betaflight-2026.6.2.patch
constexpr uint16_t MSP2_SENSOR_ODOMETRY = 0x3013; // MSP v2, added by betaflight-2026.6.2.patch

enum class State { INIT, STARTED, ARMING, REPOSITIONING, HOVER, LANDING, OFFBOARD };
constexpr const char *STATE_NAMES[] = {"INIT", "STARTED", "ARMING", "REPOSITIONING", "HOVER", "LANDING", "OFFBOARD"};

class BetaflightInterface : public rclcpp::Node
{
public:
    BetaflightInterface();
    ~BetaflightInterface();

private:
    // Parameters - Guidance, through the POS HOLD and ALTHOLD sticks (see betaflight-2026.6.cli)
    double POSITION_GAIN, ALTITUDE_GAIN, MAX_CLIMB, LAND_SPEED, YAW_GAIN, MAX_YAW_RATE;
    // Parameters - Action completion and timeouts
    double TOUCHDOWN_TIME, ARRIVAL_DISTANCE, ARRIVAL_SPEED, ARMING_TIMEOUT, RC_OVERRIDE_TIMEOUT;
    // Parameters - Whether Betaflight fuses /odom with GNSS=contested|none
    bool FUSE_ODOM_IN_AP;
    std::vector<double> START_LLA;

    // MSP link
    const std::vector<uint8_t> state_cmds_; // Replies handled in this order
    int fd_;
    std::vector<uint8_t> rx_;
    rclcpp::Time request_time_; // Of the last MSP_MULTIPLE_MSP
    int acc_1g_;

    // Betaflight state, from MSP replies
    bool status_received_, armed_, gps_fix_, hover_read_;
    bool estimate_read_, xy_valid_, heading_valid_, in_control_; // From MSP2_POSITION_ESTIMATE, the last two for POS HOLD
    uint32_t arming_disable_flags_;
    uint16_t hover_pwm_; // ap_hover_throttle
    std::array<double, 3> position_; // m, east, north of the arming point and altitude above it (Betaflight's estimate)
    std::array<double, 3> velocity_; // m/s, ENU (Betaflight's estimate)
    double heading_; // rad, clockwise from north

    // Interface state
    State state_;
    rclcpp::Time state_since_;
    bool descended_; // While landing, the descent began
    rclcpp::Time quiet_since_; // While landing, neither descending nor moving since
    GeographicLib::LocalCartesian home_; // ENU from the arming point
    bool home_set_; // For the current arming
    double home_altitude_; // m, MSL of the arming point
    std::array<double, 3> target_; // m, east, north, up from home
    double speed_; // m/s, horizontal speed limit, from set_speed
    double target_heading_; // rad, clockwise from north, set with target_ (the bearing to it, as PX4 and ArduPilot)
    double takeoff_altitude_; // m
    std::string offboard_controller_;
    double offboard_duration_; // s
    sensor_msgs::msg::Joy rc_override_;
    rclcpp::Time rc_override_time_;
    std::array<double, 2> odom_at_arming_; // m, east, north in /odom of the arming point
    rclcpp::Time odom_time_; // Of the last /odom sent to Betaflight
    GoalHandle<Takeoff> takeoff_goal_;
    GoalHandle<Land> land_goal_;
    GoalHandle<Offboard> offboard_goal_;

    rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr attitude_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
    rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr global_position_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr local_position_pub_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr velocity_pub_;
    rclcpp::Publisher<autopilot_interface_msgs::msg::OffboardFlag>::SharedPtr offboard_flag_pub_;
    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr rc_override_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp_action::Server<Takeoff>::SharedPtr takeoff_server_;
    rclcpp_action::Server<Land>::SharedPtr land_server_;
    rclcpp_action::Server<Offboard>::SharedPtr offboard_server_;
    rclcpp::Service<SetReposition>::SharedPtr reposition_service_;
    rclcpp::Service<SetSpeed>::SharedPtr speed_service_;
    rclcpp::TimerBase::SharedPtr timer_, offboard_flag_timer_, printout_timer_;

    // Callbacks
    void rc_override_callback(const sensor_msgs::msg::Joy::SharedPtr msg);
    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg);
    void offboard_flag_callback();
    void printout_callback();

    // MSP link
    static int open_device(const std::string &device);
    void send_msp(uint16_t cmd, const std::vector<uint8_t> &payload = {});
    void step();
    void handle(uint16_t cmd, const uint8_t *d, size_t size);

    // State machine and RC channels
    void update_state();
    std::vector<uint8_t> rc_channels() const;
    double hold_throttle(double stick) const;
    std::array<double, 3> offset() const;
    void hover_here();
    bool arrived() const;
    bool odom_valid() const;
    bool rc_override_valid() const;

    // Actions and services
    rclcpp_action::GoalResponse takeoff_handle_goal(const rclcpp_action::GoalUUID &uuid, std::shared_ptr<const Takeoff::Goal> goal);
    rclcpp_action::CancelResponse takeoff_handle_cancel(const GoalHandle<Takeoff> goal_handle);
    void takeoff_handle_accepted(const GoalHandle<Takeoff> goal_handle);
    rclcpp_action::GoalResponse land_handle_goal(const rclcpp_action::GoalUUID &uuid, std::shared_ptr<const Land::Goal> goal);
    rclcpp_action::CancelResponse land_handle_cancel(const GoalHandle<Land> goal_handle);
    void land_handle_accepted(const GoalHandle<Land> goal_handle);
    rclcpp_action::GoalResponse offboard_handle_goal(const rclcpp_action::GoalUUID &uuid, std::shared_ptr<const Offboard::Goal> goal);
    rclcpp_action::CancelResponse offboard_handle_cancel(const GoalHandle<Offboard> goal_handle);
    void offboard_handle_accepted(const GoalHandle<Offboard> goal_handle);
    void set_reposition_callback(const std::shared_ptr<SetReposition::Request> request, std::shared_ptr<SetReposition::Response> response);

    // Utility
    void set_state(State state);
    template <typename ActionT>
    void feedback(const GoalHandle<ActionT> &goal, const std::string &message);
    template <typename ActionT>
    void finish(GoalHandle<ActionT> &goal, bool success, const std::string &message);
    static std::string hex(uint32_t value);
    static uint8_t checksum(const std::vector<uint8_t> &frame, size_t end, bool v2);
};

#endif // AUTOPILOT_INTERFACE__BETAFLIGHT_INTERFACE_HPP_
