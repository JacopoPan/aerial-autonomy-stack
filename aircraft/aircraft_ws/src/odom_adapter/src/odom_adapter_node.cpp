// Re-publishes the ODOM backend's odometry as base_link's pose on /odom
// /odom is ENU: it starts at base_link's start point with the autopilot's heading (x East), which has 10s to settle after boot
// Pose only, no covariance; max_rate_hz output, rates and latency logged every 10s
// With fuse_odom_in_ap, also to PX4 (external vision) or ArduPilot (MAVROS's odometry plugin); betaflight_interface sends it to Betaflight
// Naming: a_in_b is frame a's pose in frame b, so a_in_c = b_in_c * a_in_b
#include <algorithm>
#include <cmath>
#include <memory>
#include <string>

#include <Eigen/Geometry>
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

using nav_msgs::msg::Odometry;

class OdomAdapterNode : public rclcpp::Node
{
public:
    OdomAdapterNode() : Node("odom_adapter_node"), tf_buffer_(this->get_clock())
    {
        // Parameters (also "nose_up" and "fuse_odom_in_ap" below)
        const std::string autopilot = this->declare_parameter<std::string>("autopilot", "px4");
        const auto drone_id = this->declare_parameter<int64_t>("drone_id", 1);
        odom_topic_ = this->declare_parameter<std::string>("odom_topic", "/kiss/odometry");
        body_frame_ = this->declare_parameter<std::string>("body_frame", "base_link"); // The TF frame whose pose odom_topic gives
        min_period_s_ = 1.0 / this->declare_parameter<double>("max_rate_hz", 30.0); // OpenVINS's odometry comes at IMU rate

        // For ArduPilot's tailsitters, base_link's x axis points up on the ground
        if (this->declare_parameter<bool>("nose_up", false)) {
            start_tilt_ = Eigen::AngleAxisd(-M_PI / 2.0, Eigen::Vector3d::UnitY());
        }

        // If the backend tracks a part other than the center (i.e. IMU or LiDAR), listen to TF to know where each part is mounted
        if (body_frame_ != "base_link") { // To look up base_in_body_
            tf_listener_ = std::make_unique<tf2_ros::TransformListener>(tf_buffer_);
        }

        // Subscribers
        // 1) The odometry backend topic
        odom_sub_ = this->create_subscription<Odometry>(odom_topic_, rclcpp::SensorDataQoS(),
            [this](const Odometry::ConstSharedPtr & msg, const rclcpp::MessageInfo & info) { odom_callback(*msg, info); });
        RCLCPP_INFO(this->get_logger(), "odom_adapter_node started for %s, from %s (pose of %s)", autopilot.c_str(), odom_topic_.c_str(), body_frame_.c_str());
        // 2) Odometry backends don't know where north is, but the autopilot does
        const std::string ns = "/Drone" + std::to_string(drone_id);
        if (autopilot == "px4") {
            px4_sub_ = this->create_subscription<px4_msgs::msg::VehicleLocalPosition>(ns + "/fmu/out/vehicle_local_position_v1", rclcpp::SensorDataQoS(),
                [this](const px4_msgs::msg::VehicleLocalPosition::ConstSharedPtr & msg) { heading_ = msg->heading; });
        } else if (autopilot == "ardupilot") { // Not from compass_hdg, because it is undefined when nose up
            ardupilot_sub_ = this->create_subscription<sensor_msgs::msg::Imu>("/mavros/imu/data", rclcpp::SensorDataQoS(),
                [this](const sensor_msgs::msg::Imu::ConstSharedPtr & msg) {
                    const auto & q = msg->orientation; // ENU, level also when nose up
                    heading_ = M_PI / 2.0 - std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
                });
        } else if (autopilot == "betaflight") {
            betaflight_sub_ = this->create_subscription<geometry_msgs::msg::Vector3Stamped>(ns + "/attitude", rclcpp::SensorDataQoS(),
                [this](const geometry_msgs::msg::Vector3Stamped::ConstSharedPtr & msg) { heading_ = msg->vector.z; });
        } else {
            RCLCPP_ERROR(this->get_logger(), "Unknown autopilot parameter: %s. Use 'px4', 'ardupilot', or 'betaflight'.", autopilot.c_str());
        }

        // Publishers
        // 1) Betaflight's interface directly reads this (/odom also goes to the offboard_control nodes)
        odom_pub_ = this->create_publisher<Odometry>("/odom", 10);
        // 2) PX4 and ArduPilot have additional dedicated publisher to fuse the odometry in their state
        if (this->declare_parameter<bool>("fuse_odom_in_ap", false)) {
            if (autopilot == "px4") {
                px4_odom_pub_ = this->create_publisher<px4_msgs::msg::VehicleOdometry>(ns + "/fmu/in/vehicle_visual_odometry", 10);
            } else if (autopilot == "ardupilot") {
                mavros_odom_pub_ = this->create_publisher<Odometry>("/mavros/odometry/out", 10);
            }
        }
    }

private:
    std::string odom_topic_;
    std::string body_frame_;
    double min_period_s_;

    tf2_ros::Buffer tf_buffer_;
    std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

    rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr px4_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr ardupilot_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr betaflight_sub_;
    rclcpp::Subscription<Odometry>::SharedPtr odom_sub_;
    rclcpp::Publisher<Odometry>::SharedPtr odom_pub_;
    rclcpp::Publisher<px4_msgs::msg::VehicleOdometry>::SharedPtr px4_odom_pub_;
    rclcpp::Publisher<Odometry>::SharedPtr mavros_odom_pub_;

    double heading_ = NAN; // The autopilot's heading (rad, clockwise from north), last received
    Eigen::AngleAxisd start_tilt_ = Eigen::AngleAxisd::Identity(); // base_link's attitude on the ground, with heading East
    rclcpp::Time first_stamp_{0, 0, RCL_ROS_TIME}; // Of the first odometry received with a heading
    Eigen::Isometry3d base_in_body_ = Eigen::Isometry3d::Identity(); // Static
    Eigen::Isometry3d backend_in_odom_ = Eigen::Isometry3d::Identity(); // The backend's fixed frame in odom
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
    } stats_;

    void odom_callback(const Odometry & msg, const rclcpp::MessageInfo & info)
    {
        // Ask (once) where the tracked part (IMU, LiDAR) is mounted
        if (tf_listener_) { // base_in_body_ not looked up yet
            try {
                base_in_body_ = tf2::transformToEigen(tf_buffer_.lookupTransform(body_frame_, "base_link", tf2::TimePointZero));
                tf_listener_.reset();
            } catch (const tf2::TransformException & e) {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Waiting for the TF %s -> base_link: %s", body_frame_.c_str(), e.what());
                return;
            }
        }

        // Get time and pose
        const rclcpp::Time stamp(msg.header.stamp, RCL_ROS_TIME);
        const auto & p = msg.pose.pose;

        // Go from the tracked part to the center
        const Eigen::Isometry3d body_in_backend = Eigen::Translation3d(p.position.x, p.position.y, p.position.z) * Eigen::Quaterniond(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z).normalized();
        const Eigen::Isometry3d base_in_backend = body_in_backend * base_in_body_;

        // Skip messages with no time, invalid numbers, or if there's no heading yet
        if (stamp.nanoseconds() == 0 || !base_in_backend.matrix().allFinite()) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Skipping odometry without stamp or with NaNs");
            return;
        }
        if (!std::isfinite(heading_)) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Waiting for the autopilot's heading");
            return;
        }

        // A new publisher indicates a restarted backend, with a new fixed frame
        const rmw_gid_t & gid = info.get_rmw_message_info().publisher_gid;
        const bool new_publisher = !std::equal(std::begin(gid.data), std::end(gid.data), std::begin(publisher_gid_.data));
        publisher_gid_ = gid;
        if (first_stamp_.nanoseconds() == 0) {
            first_stamp_ = stamp;
        }

        // Core logic block
        // Find how the backend's axes sit on AAS's map (backend_in_odom_): at the start, and again if the backend restarts
        if ((stamp - first_stamp_).seconds() < 10.0) {
            // First 10s of odometry: THE DRONE MUST STAND STILL, its pose is assumed (any movement is missed and stays as an error in /odom)
            // Assumed pose: at the origin, with the autopilot's heading (from compass to ENU: from East, counterclockwise), level or nose up
            base_in_odom_ = Eigen::AngleAxisd(M_PI / 2.0 - heading_, Eigen::Vector3d::UnitZ()) * start_tilt_;
            // The backend has its own pose for the same drone: place its axes so that the two poses match
            backend_in_odom_ = base_in_odom_ * base_in_backend.inverse();
            // Redone at every message because the heading still changes after boot (compass alignment, magnetic declination), the last one stays
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Do not move or take off yet (first 10s of odometry): odom starts with heading %.1f deg (clockwise from north)", heading_ * 180.0 / M_PI);
        } else if (new_publisher) {
            // The backend restarted with new axes: place them so that the drone is at its last known pose, and /odom continues without a jump
            backend_in_odom_ = base_in_odom_ * base_in_backend.inverse();
            RCLCPP_WARN(this->get_logger(), "New publisher on %s (backend restarted?): odom continues from the last pose", odom_topic_.c_str());
        }
        // For every message: move the backend's pose to AAS's map
        base_in_odom_ = backend_in_odom_ * base_in_backend;

        // Compute and print rates and latency every 10s for diagnostics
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

        // Throttle publishing to at most max_rate_hz
        const double since_sent_s = (stamp - last_sent_).seconds();
        if (since_sent_s >= 0.0 && since_sent_s < min_period_s_) {
            return;
        }
        last_sent_ = stamp;
        stats_.sent++;

        // Publish
        Odometry odom; // Pose only, no covariance
        odom.header.stamp = msg.header.stamp;
        odom.header.frame_id = "odom";
        odom.child_frame_id = "base_link";
        odom.pose.pose = tf2::toMsg(base_in_odom_);
        odom_pub_->publish(odom);
        if (px4_odom_pub_) { // Position only (all that EKF2_EV_CTRL=1 uses), in NED
            px4_msgs::msg::VehicleOdometry px4_odom;
            px4_odom.timestamp_sample = stamp.nanoseconds() / 1000;
            px4_odom.pose_frame = px4_msgs::msg::VehicleOdometry::POSE_FRAME_NED;
            const Eigen::Vector3f enu = base_in_odom_.translation().cast<float>();
            px4_odom.position = {enu.y(), enu.x(), -enu.z()};
            px4_odom_pub_->publish(px4_odom);
        }
        if (mavros_odom_pub_) {
            mavros_odom_pub_->publish(odom);
        }
    }
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<OdomAdapterNode>());
    rclcpp::shutdown();
    return 0;
}
