// Re-publishes the ODOM backend's odometry as base_link's pose on /odom
// /odom is ENU: it starts at base_link's first pose with the autopilot's heading (x East)
// Pose only, no covariance, stamped at the pose's time; max_rate_hz output, rates and latency logged every 10s
// Naming: a_in_b is frame a's pose in frame b, so a_in_c = b_in_c * a_in_b
#include <algorithm>
#include <cmath>
#include <memory>
#include <optional>
#include <string>

#include <Eigen/Geometry>
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <std_msgs/msg/float64.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

using nav_msgs::msg::Odometry;

class OdomAdapterNode : public rclcpp::Node
{
public:
    OdomAdapterNode() : Node("odom_adapter_node"), tf_buffer_(this->get_clock())
    {
        const std::string autopilot = this->declare_parameter<std::string>("autopilot", "px4");
        const auto drone_id = this->declare_parameter<int64_t>("drone_id", 1);
        odom_topic_ = this->declare_parameter<std::string>("odom_topic", "/kiss/odometry");
        body_frame_ = this->declare_parameter<std::string>("body_frame", "base_link"); // The TF frame whose pose odom_topic gives
        min_period_s_ = 1.0 / this->declare_parameter<double>("max_rate_hz", 30.0); // OpenVINS's odometry comes at IMU rate
        stamp_offset_ = rclcpp::Duration::from_seconds(this->declare_parameter<double>("stamp_offset_s", 0.0)); // How much later each pose is than its stamp on odom_topic (KISS-ICP: one LiDAR frame, see aircraft.yml.erb)

        if (body_frame_ != "base_link") { // To look up base_in_body_
            tf_listener_ = std::make_unique<tf2_ros::TransformListener>(tf_buffer_);
        }

        // The autopilot's heading (clockwise from north), for odom's first pose
        const std::string ns = "/Drone" + std::to_string(drone_id);
        if (autopilot == "px4") { // Before its first heading reset (the magnetometer's alignment), PX4's heading is 0
            px4_sub_ = this->create_subscription<px4_msgs::msg::VehicleLocalPosition>(ns + "/fmu/out/vehicle_local_position_v1", rclcpp::SensorDataQoS(),
                [this](const px4_msgs::msg::VehicleLocalPosition::ConstSharedPtr & msg) { if (msg->heading_reset_counter > 0) { heading_ = msg->heading; } });
        } else if (autopilot == "ardupilot") { // From GLOBAL_POSITION_INT, sent also without a position
            ardupilot_sub_ = this->create_subscription<std_msgs::msg::Float64>("/mavros/global_position/compass_hdg", rclcpp::SensorDataQoS(),
                [this](const std_msgs::msg::Float64::ConstSharedPtr & msg) { heading_ = msg->data * M_PI / 180.0; });
        } else if (autopilot == "betaflight") {
            betaflight_sub_ = this->create_subscription<geometry_msgs::msg::Vector3Stamped>(ns + "/attitude", rclcpp::SensorDataQoS(),
                [this](const geometry_msgs::msg::Vector3Stamped::ConstSharedPtr & msg) { heading_ = msg->vector.z; });
        } else {
            RCLCPP_ERROR(this->get_logger(), "Unknown autopilot parameter: %s. Use 'px4', 'ardupilot', or 'betaflight'.", autopilot.c_str());
        }

        odom_pub_ = this->create_publisher<Odometry>("/odom", 10);
        odom_sub_ = this->create_subscription<Odometry>(odom_topic_, rclcpp::SensorDataQoS(),
            [this](const Odometry::ConstSharedPtr & msg, const rclcpp::MessageInfo & info) { odom_callback(*msg, info); });
        RCLCPP_INFO(this->get_logger(), "odom_adapter_node started for %s, from %s (pose of %s)", autopilot.c_str(), odom_topic_.c_str(), body_frame_.c_str());
    }

private:
    std::string odom_topic_;
    std::string body_frame_;
    double min_period_s_;
    rclcpp::Duration stamp_offset_{0, 0};

    tf2_ros::Buffer tf_buffer_;
    std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

    rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr px4_sub_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr ardupilot_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr betaflight_sub_;
    rclcpp::Subscription<Odometry>::SharedPtr odom_sub_;
    rclcpp::Publisher<Odometry>::SharedPtr odom_pub_;

    double heading_ = NAN; // The autopilot's heading (rad, clockwise from north), last received
    Eigen::Isometry3d base_in_body_ = Eigen::Isometry3d::Identity(); // Static, looked up while tf_listener_ exists
    std::optional<Eigen::Isometry3d> backend_in_odom_; // The backend's fixed frame in odom, set by the first pose
    Eigen::Isometry3d base_in_odom_ = Eigen::Isometry3d::Identity(); // Last received
    rmw_gid_t publisher_gid_{}; // The backend's publisher, last received
    rclcpp::Time last_sent_{0, 0, RCL_ROS_TIME};

    struct Stats {
        rclcpp::Time start{0, 0, RCL_ROS_TIME}; // Stamp of the first odometry received
        int received = 0;
        int sent = 0;
        double latency_sum_ms = 0.0;
        double latency_min_ms = 0.0;
        double latency_max_ms = 0.0;
    } stats_; // Since the last log

    void odom_callback(const Odometry & msg, const rclcpp::MessageInfo & info)
    {
        if (tf_listener_) { // base_in_body_ not looked up yet
            try {
                base_in_body_ = tf2::transformToEigen(tf_buffer_.lookupTransform(body_frame_, "base_link", tf2::TimePointZero));
                tf_listener_.reset();
            } catch (const tf2::TransformException & e) {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Waiting for the TF %s -> base_link: %s", body_frame_.c_str(), e.what());
                return;
            }
        }
        const rclcpp::Time stamp = rclcpp::Time(msg.header.stamp, RCL_ROS_TIME) + stamp_offset_; // The pose's time
        const auto & p = msg.pose.pose;
        const Eigen::Isometry3d body_in_backend = Eigen::Translation3d(p.position.x, p.position.y, p.position.z) * Eigen::Quaterniond(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z).normalized();
        const Eigen::Isometry3d base_in_backend = body_in_backend * base_in_body_;
        if (msg.header.stamp == builtin_interfaces::msg::Time{} || !base_in_backend.matrix().allFinite()) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Skipping odometry without stamp or with NaNs");
            return;
        }

        // A new publisher is a restarted backend, with a new fixed frame
        const rmw_gid_t & gid = info.get_rmw_message_info().publisher_gid;
        const bool new_publisher = !std::equal(std::begin(gid.data), std::end(gid.data), std::begin(publisher_gid_.data));
        publisher_gid_ = gid;
        if (!backend_in_odom_) { // First pose: move it to the origin, then turn it about the vertical to the autopilot's heading
            if (!std::isfinite(heading_)) {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Waiting for the autopilot's heading");
                return;
            }
            const Eigen::Vector3d forward = base_in_backend.linear().col(0); // base_link's x axis
            const double yaw_in_backend = std::atan2(forward.y(), forward.x());
            const double yaw_in_odom = M_PI / 2.0 - heading_; // ENU: from East, counterclockwise
            backend_in_odom_ = Eigen::AngleAxisd(yaw_in_odom - yaw_in_backend, Eigen::Vector3d::UnitZ()) * Eigen::Translation3d(-base_in_backend.translation());
            RCLCPP_INFO(this->get_logger(), "odom starts with heading %.1f deg (clockwise from north)", heading_ * 180.0 / M_PI);
        } else if (new_publisher) { // Keep base_link's last pose in odom
            backend_in_odom_ = base_in_odom_ * base_in_backend.inverse();
            RCLCPP_WARN(this->get_logger(), "New publisher on %s (backend restarted?): odom continues from the last pose", odom_topic_.c_str());
        }
        base_in_odom_ = *backend_in_odom_ * base_in_backend;

        // Rates and latency, logged every 10s
        const double latency_ms = (this->now() - stamp).seconds() * 1e3;
        if (stats_.received == 0) {
            stats_.start = stamp;
            stats_.latency_min_ms = latency_ms;
            stats_.latency_max_ms = latency_ms;
        }
        stats_.received++;
        stats_.latency_sum_ms += latency_ms;
        stats_.latency_min_ms = std::min(stats_.latency_min_ms, latency_ms);
        stats_.latency_max_ms = std::max(stats_.latency_max_ms, latency_ms);
        const double elapsed_s = (stamp - stats_.start).seconds();
        if (elapsed_s >= 10.0) {
            RCLCPP_INFO(this->get_logger(), "%.1f Hz in, %.1f Hz out, latency min %.0f ms, mean %.0f ms, max %.0f ms",
                        stats_.received / elapsed_s, stats_.sent / elapsed_s, stats_.latency_min_ms, stats_.latency_sum_ms / stats_.received, stats_.latency_max_ms);
            stats_ = {};
        }

        // At most max_rate_hz
        const double since_sent_s = (stamp - last_sent_).seconds();
        if (since_sent_s >= 0.0 && since_sent_s < min_period_s_) {
            return;
        }
        last_sent_ = stamp;
        stats_.sent++;

        Odometry odom; // Pose only, no covariance
        odom.header.stamp = stamp;
        odom.header.frame_id = "odom";
        odom.child_frame_id = "base_link";
        odom.pose.pose = tf2::toMsg(base_in_odom_);
        odom_pub_->publish(odom);
    }
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<OdomAdapterNode>());
    rclcpp::shutdown();
    return 0;
}
