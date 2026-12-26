#include "ardupilot_interface.hpp"

ArdupilotInterface::ArdupilotInterface() : Node("ardupilot_interface"),
    active_srv_or_act_flag_(false), aircraft_fsm_state_(ArdupilotInterfaceState::STARTED),
    active_offboard_controller_name_(""), offboard_flag_frequency(10), offboard_flag_count_(0), last_offboard_flag_count_(0),
    target_system_id_(-1), mav_state_(-1), mav_type_(-1),
    armed_flag_(false), ardupilot_mode_(""),
    lat_(NAN), lon_(NAN), alt_(NAN), alt_ellipsoid_(NAN),
    x_(NAN), y_(NAN), z_(NAN),  vx_(NAN), vy_(NAN), vz_(NAN), ve_(NAN), vn_(NAN), vu_(NAN),
    ref_lat_(NAN), ref_lon_(NAN), ref_alt_(NAN),
    true_airspeed_m_s_(NAN), heading_(NAN), gnss_good_(true), ekf3_source_set_(1),
    home_lat_(NAN), home_lon_(NAN), home_alt_(NAN)
{
    RCLCPP_INFO(this->get_logger(), "ArduPilot interfacing!");
    RCLCPP_INFO(this->get_logger(), "namespace: %s", this->get_namespace());
    // Check and log whether simulation time is enabled or not
    if (this->get_parameter("use_sim_time").as_bool()) {
        RCLCPP_INFO(this->get_logger(), "Simulation time is enabled.");
    } else {
        RCLCPP_INFO(this->get_logger(), "Simulation time is disabled.");
    }
    last_offboard_flag_rate_check_time_ = this->get_clock()->now(); // Monitor the rate of offboard flag
    // Initialize the arrays
    position_.fill(NAN);
    q_.fill(NAN);
    velocity_.fill(NAN);
    angular_velocity_.fill(NAN);

    // Parameters - Reposition service
    REPOSITION_REQ_DELAY_MS = static_cast<int>(this->declare_parameter<int>("reposition_req_delay_ms", 100)); // Delay in ms between repeated change mode requests and repeated target pose publications
    REPOSITION_PUB_RETRIES = static_cast<int>(this->declare_parameter<int>("reposition_pub_retries", 3)); // Number of time the target pose is published
    REPOSITION_MODE_RETRIES = static_cast<int>(this->declare_parameter<int>("reposition_mode_retries", 10)); // Max AUTO->GUIDED switch attempts before failing the reposition
    // Parameters - Action Handle Accepted (Landing, Offboard, Orbit, Takeoff)
    ACTION_LOOP_RATE_HZ = static_cast<int>(this->declare_parameter<int>("action_loop_rate_hz", 100)); // Frequency of the while loops in long duration action handles for takeoff, landing, orbit, and offboard
    ACTION_REQ_DELAY_SEC = this->declare_parameter<double>("action_req_delay_sec", 1.0); // Delay between successive service requests in long duration action handles
    // Parameters - Landing
    MC_LAND_INIT_DIST_THRESH = this->declare_parameter<double>("mc_land_init_dist_thresh", 5.0); // Distance (m) from home, for a multicopter, to start the final landing descent
    VTOL_LAND_LOITER_DIST = this->declare_parameter<double>("vtol_land_loiter_dist", 300.0); // Distance (m) from home, for a VTOL, of the pre-landing loiter descent
    VTOL_LAND_LOITER_RADIUS = this->declare_parameter<double>("vtol_land_loiter_radius", 150.0); // Radius (m), for a VTOL, of the pre-landing loiter descent
    VTOL_LAND_LOITER_ALT = this->declare_parameter<double>("vtol_land_loiter_alt", 150.0); // Initial altitude (m), for a VTOL, of the pre-landing loiter descent
    VTOL_LAND_LOITER_EXIT_DIST_THRESH = this->declare_parameter<double>("vtol_land_loiter_exit_dist_thresh", 30.0); // Threshold (m) in X-Y to exit the pre-landing loiter descent
    VTOL_LAND_LOITER_EXIT_ALT_THRESH = this->declare_parameter<double>("vtol_land_loiter_exit_alt_thresh", 10.0); // Threshold (m) in Z to exit the pre-landing loiter descent
    VTOL_LAND_LOITER_EXIT_HEADING_THRESH = this->declare_parameter<double>("vtol_land_loiter_exit_heading_thresh", 10.0); // Threshold (deg) in desired approach heading to exit the pre-landing loiter descent
    LAND_COMPLETED_ALT_THRESH = this->declare_parameter<double>("land_completed_alt_thresh", 2.0); // Altitude (m) from home, for a multicopter or VTOL, to consider the landing action complete
    // Parameters - Offboard
    OFFBOARD_GUIDED_CONFIRMATION_GRACE_SEC = this->declare_parameter<double>("offboard_guided_confirmation_grace_sec", 3.0); // Grace period (s) (or max_duration_sec if shorter) for GUIDED MODE to be confirmed at the beginning of an Offboard action, any subsequent mode switch ends the action
    // Parameters - Orbit
    MC_ORBIT_SPEED_MS = this->declare_parameter<double>("mc_orbit_speed_ms", 5.0); // Tangential speed (m/s) of the orbit for quads, converted to CIRCLE_RATE (deg/s) based on the target radius
    // Parameters - Takeoff
    MC_TAKEOFF_COMPLETED_RATIO = this->declare_parameter<double>("mc_takeoff_completed_ratio", 0.9); // Percentage of the target altitude, for a multicopter, to consider the takeoff action complete
    VTOL_TAKEOFF_ALT_THRESH = this->declare_parameter<double>("vtol_takeoff_alt_thresh", 2.0); // Altitude (m) to switch to state VTOL_TAKEOFF_HEADING (Unused)
    VTOL_TAKEOFF_TRANSITION_WAIT_SEC = this->declare_parameter<double>("vtol_takeoff_transition_wait_sec", 10.0); // Time in seconds to wait in CRUISE mode before sending the VTOL takeoff loiter mission
    VTOL_TAKEOFF_LOITER_RADIUS = this->declare_parameter<double>("vtol_takeoff_loiter_radius", 200.0); // Radius (m), for a VTOL, of the post-takeoff loiter
    // Parameters - Whether ArduPilot fuses /odom with GNSS=contested|none
    FUSE_ODOM_IN_AP = this->declare_parameter<bool>("fuse_odom_in_ap", false); // Note: False leaves ArduPilot to its GNSS, True sends START_LLA if ArduPilot has no origin or home, and selects /odom when the GNSS is poor or missing
    START_LLA = this->declare_parameter<std::vector<double>>("start_lla", {0.0, 0.0, 0.0}); // Latitude, longitude, altitude (AMSL) of the start point, only used if fuse_odom_in_ap is true

    // MAVROS Publishers
    rclcpp::QoS qos_profile_pub(10);  // Depth of 10
    qos_profile_pub.durability(rclcpp::DurabilityPolicy::TransientLocal);  // Or rclcpp::DurabilityPolicy::Volatile
    setpoint_pos_pub_= this->create_publisher<GlobalPositionTarget>("/mavros/setpoint_raw/global", qos_profile_pub);

    // Offboard flag publisher
    offboard_flag_pub_ = this->create_publisher<autopilot_interface_msgs::msg::OffboardFlag>("/offboard_flag", qos_profile_pub);

    // Create callback groups (Reentrant or MutuallyExclusive)
    callback_group_printout_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive); // Strictly sequential callbacks
    callback_group_offboard_control_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive); // Strictly sequential callbacks
    callback_group_subscriber_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant); // Listen to subscribers in parallel
    callback_group_service_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant); // Services are parallel but refused if active_srv_or_act_flag_ is true
    callback_group_action_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant); // Actions are parallel but refused if active_srv_or_act_flag_ is true

    // Timers
    ardupilot_interface_printout_timer_ = this->create_wall_timer( // Follow wall clock for printouts
        3s, // Timer period of 3 seconds
        std::bind(&ArdupilotInterface::ardupilot_interface_printout_callback, this),
        callback_group_printout_
    );
    offboard_flag_timer_ = rclcpp::create_timer(this, this->get_clock(),
        std::chrono::nanoseconds(1000000000 / offboard_flag_frequency),
        std::bind(&ArdupilotInterface::offboard_flag_callback, this),
        callback_group_offboard_control_
    );

    // Subscribers configuration
    auto subscriber_options = rclcpp::SubscriptionOptions();
    subscriber_options.callback_group = callback_group_subscriber_;
    rclcpp::QoS qos_profile_sub(rclcpp::QoSInitialization::from_rmw(rmw_qos_profile_default));
    qos_profile_sub.keep_last(10);  // History: KEEP_LAST with depth 10
    qos_profile_sub.reliability(rclcpp::ReliabilityPolicy::BestEffort);

    // MAVROS subscribers
    mavros_global_position_global_sub_= this->create_subscription<NavSatFix>(
        "/mavros/global_position/global", qos_profile_sub, // 10Hz
        std::bind(&ArdupilotInterface::global_position_global_sub_callback, this, std::placeholders::_1), subscriber_options);
    mavros_local_position_odom_sub_= this->create_subscription<Odometry>(
        "/mavros/local_position/odom", qos_profile_sub, // 10Hz
        std::bind(&ArdupilotInterface::local_position_odom_callback, this, std::placeholders::_1), subscriber_options);
    mavros_global_position_local_sub_ = this->create_subscription<Odometry>(
        "/mavros/global_position/local", qos_profile_sub, // 10Hz
        std::bind(&ArdupilotInterface::global_position_local_callback, this, std::placeholders::_1), subscriber_options);
    mavros_local_position_vel_local_sub_ = this->create_subscription<TwistStamped>(
        "/mavros/local_position/velocity_local", qos_profile_sub, // 10Hz
        std::bind(&ArdupilotInterface::local_position_vel_local_callback, this, std::placeholders::_1), subscriber_options);
    mavros_vfr_hud_sub_ = this->create_subscription<VfrHud>(
        "/mavros/vfr_hud", qos_profile_sub, // 10Hz
        std::bind(&ArdupilotInterface::vfr_hud_callback, this, std::placeholders::_1), subscriber_options);
    mavros_home_position_home_sub_ = this->create_subscription<HomePosition>(
        "/mavros/home_position/home", qos_profile_sub, // 1Hz
        std::bind(&ArdupilotInterface::home_position_home_callback, this, std::placeholders::_1), subscriber_options);
    mavros_state_sub_ = this->create_subscription<State>(
        "/mavros/state", qos_profile_sub, //2Hz
        std::bind(&ArdupilotInterface::state_callback, this, std::placeholders::_1), subscriber_options);

    if (FUSE_ODOM_IN_AP) {
        // MAVROS subscriber to choose between the GNSS and /odom
        mavros_global_position_raw_fix_sub_ = this->create_subscription<NavSatFix>(
            "/mavros/global_position/raw/fix", qos_profile_sub, // 1Hz
            std::bind(&ArdupilotInterface::global_position_raw_fix_callback, this, std::placeholders::_1), subscriber_options);
        // MAVROS publisher, to send START_LLA as the origin
        set_gp_origin_pub_ = this->create_publisher<GeoPointStamped>("/mavros/global_position/set_gp_origin", qos_profile_pub);
    }

    // MAVROS service clients
    vehicle_info_client_ = this->create_client<VehicleInfoGet>("/mavros/vehicle_info_get");
    arming_client_ = this->create_client<CommandBool>("/mavros/cmd/arming");
    command_long_client_ = this->create_client<CommandLong>("/mavros/cmd/command");
    takeoff_client_ = this->create_client<CommandTOL>("/mavros/cmd/takeoff");
    landing_client_ = this->create_client<CommandTOL>("/mavros/cmd/land");
    set_param_client_ = this->create_client<ParamSetV2>("/mavros/param/set");
    set_mode_client_ = this->create_client<SetMode>("/mavros/set_mode");
    wp_push_client_ = this->create_client<WaypointPush>("/mavros/mission/push");
    set_wp_client_ = this->create_client<WaypointSetCurrent>("/mavros/mission/set_current");

    // Services
    set_speed_service_ = this->create_service<autopilot_interface_msgs::srv::SetSpeed>(
        "set_speed", std::bind(&ArdupilotInterface::set_speed_callback, this, std::placeholders::_1, std::placeholders::_2),
        rclcpp::ServicesQoS(), callback_group_service_);
    set_reposition_service_ = this->create_service<autopilot_interface_msgs::srv::SetReposition>(
        "set_reposition", std::bind(&ArdupilotInterface::set_reposition_callback, this, std::placeholders::_1, std::placeholders::_2),
        rclcpp::ServicesQoS(), callback_group_service_);

    // Actions
    land_action_server_ = rclcpp_action::create_server<autopilot_interface_msgs::action::Land>(this, "land_action",
            std::bind(&ArdupilotInterface::land_handle_goal, this, std::placeholders::_1, std::placeholders::_2),
            std::bind(&ArdupilotInterface::land_handle_cancel, this, std::placeholders::_1),
            std::bind(&ArdupilotInterface::land_handle_accepted, this, std::placeholders::_1),
            rcl_action_server_get_default_options(), callback_group_action_);
    takeoff_action_server_ = rclcpp_action::create_server<autopilot_interface_msgs::action::Takeoff>(this, "takeoff_action",
            std::bind(&ArdupilotInterface::takeoff_handle_goal, this, std::placeholders::_1, std::placeholders::_2),
            std::bind(&ArdupilotInterface::takeoff_handle_cancel, this, std::placeholders::_1),
            std::bind(&ArdupilotInterface::takeoff_handle_accepted, this, std::placeholders::_1),
            rcl_action_server_get_default_options(), callback_group_action_);
    orbit_action_server_ = rclcpp_action::create_server<autopilot_interface_msgs::action::Orbit>(this, "orbit_action",
            std::bind(&ArdupilotInterface::orbit_handle_goal, this, std::placeholders::_1, std::placeholders::_2),
            std::bind(&ArdupilotInterface::orbit_handle_cancel, this, std::placeholders::_1),
            std::bind(&ArdupilotInterface::orbit_handle_accepted, this, std::placeholders::_1),
            rcl_action_server_get_default_options(), callback_group_action_);
    offboard_action_server_ = rclcpp_action::create_server<autopilot_interface_msgs::action::Offboard>(this, "offboard_action",
            std::bind(&ArdupilotInterface::offboard_handle_goal, this, std::placeholders::_1, std::placeholders::_2),
            std::bind(&ArdupilotInterface::offboard_handle_cancel, this, std::placeholders::_1),
            std::bind(&ArdupilotInterface::offboard_handle_accepted, this, std::placeholders::_1),
            rcl_action_server_get_default_options(), callback_group_action_);
}

// Callbacks for subscribers (reentrant group)
void ArdupilotInterface::global_position_raw_fix_callback(const NavSatFix::SharedPtr msg)
{
    // Consider 3D fix as "good" if accurate to 1.5m (GNSS=nominal reports 0.3m, GNSS=contested >1.5m)
    std::unique_lock<std::shared_mutex> lock(node_data_mutex_); // Use unique_lock for data writes
    gnss_good_ = (msg->status.status >= NavSatStatus::STATUS_FIX) && (msg->position_covariance[0] < 1.5 * 1.5);
}
void ArdupilotInterface::global_position_global_sub_callback(const NavSatFix::SharedPtr msg)
{
    std::unique_lock<std::shared_mutex> lock(node_data_mutex_); // Use unique_lock for data writes
    lat_ = msg->latitude;
    lon_ = msg->longitude;
    alt_ellipsoid_ = msg->altitude; // Positive is above the WGS 84 ellipsoid
}
void ArdupilotInterface::local_position_odom_callback(const Odometry::SharedPtr msg)
{
    std::unique_lock<std::shared_mutex> lock(node_data_mutex_); // Use unique_lock for data writes
    position_[0] = msg->pose.pose.position.x; // ENU
    position_[1] = msg->pose.pose.position.y;
    position_[2] = msg->pose.pose.position.z;
    q_[0] = msg->pose.pose.orientation.w;
    q_[1] = msg->pose.pose.orientation.x;
    q_[2] = msg->pose.pose.orientation.y;
    q_[3] = msg->pose.pose.orientation.z;
    velocity_[0] = msg->twist.twist.linear.x; // Body frame
    velocity_[1] = msg->twist.twist.linear.y;
    velocity_[2] = msg->twist.twist.linear.z;
    angular_velocity_[0] = msg->twist.twist.angular.x; // TODO: double-check
    angular_velocity_[1] = msg->twist.twist.angular.y;
    angular_velocity_[2] = msg->twist.twist.angular.z;
    // See also topics /mavros/local_position/velocity_body, /mavros/local_position/velocity_local
}
void ArdupilotInterface::global_position_local_callback(const Odometry::SharedPtr msg)
{
    std::unique_lock<std::shared_mutex> lock(node_data_mutex_); // Use unique_lock for data writes
    // Position (ENU -> NED)
    x_ = msg->pose.pose.position.y;  // N <- E
    y_ = msg->pose.pose.position.x;  // E <- N
    z_ = -msg->pose.pose.position.z; // D <- -U
    // Velocity (ENU -> NED), NOTE: PX4's vx_, vy_, vz_ map to vn_, ve_, -vu_ instead
    vx_ = msg->twist.twist.linear.y;  // N <- E
    vy_ = msg->twist.twist.linear.x;  // E <- N
    vz_ = -msg->twist.twist.linear.z; // D <- -U
}
void ArdupilotInterface::local_position_vel_local_callback(const TwistStamped::SharedPtr msg)
{
    std::unique_lock<std::shared_mutex> lock(node_data_mutex_); // Use unique_lock for data writes
    // Velocity (World ENU)
    ve_ = msg->twist.linear.x;
    vn_ = msg->twist.linear.y;
    vu_ = msg->twist.linear.z;
}
void ArdupilotInterface::vfr_hud_callback(const VfrHud::SharedPtr msg)
{
    std::unique_lock<std::shared_mutex> lock(node_data_mutex_); // Use unique_lock for data writes
    alt_ = msg->altitude; // MSL
    heading_ = msg->heading; // degrees 0..360, also in /mavros/global_position/compass_hdg
    true_airspeed_m_s_ = msg->airspeed; // m/s
}
void ArdupilotInterface::home_position_home_callback(const HomePosition::SharedPtr msg)
{
    std::unique_lock<std::shared_mutex> lock(node_data_mutex_); // Use unique_lock for data writes
    ref_lat_ = msg->geo.latitude; // geodetic coordinates in WGS-84 datum
    ref_lon_ = msg->geo.longitude; // geodetic coordinates in WGS-84 datum
    ref_alt_ = msg->geo.altitude; // ellipsoid altitude
}
void ArdupilotInterface::state_callback(const State::SharedPtr msg)
{
    std::unique_lock<std::shared_mutex> lock(node_data_mutex_); // Use unique_lock for data writes
    // add string for msg->mode, remove in_transition_mode_; in_transition_to_fw_
    armed_flag_ = msg->armed;
    mav_state_ = msg->system_status; // MAV_STATE: MAV_STATE_CALIBRATING = 2, MAV_STATE_STANDBY = 3, MAV_STATE_ACTIVE = 4 (0: unknown, 5,6: failsafe, 8: flight termination, 1,7: boot)
    ardupilot_mode_ = msg->mode; // See https://github.com/mavlink/mavros/blob/ros2/mavros_msgs/msg/State.msg
    if ((aircraft_fsm_state_ == ArdupilotInterfaceState::LANDED) && (mav_state_ == 3)) {
        aircraft_fsm_state_ = ArdupilotInterfaceState::STARTED; // Reset ArduPilot interface state when in standby after landing
    }

    if (FUSE_ODOM_IN_AP && msg->connected) {
        // With GNSS=none or contested, force the ArduPilot origin and home to the position from parameter start_lla
        if (std::hypot(lat_, lon_) < 1.0) { // No origin yet: ArduPilot's position is close to 0, 0
            GeoPointStamped origin;
            origin.position.latitude = START_LLA[0];
            origin.position.longitude = START_LLA[1];
            origin.position.altitude = START_LLA[2] + Geoid("egm96-5")(START_LLA[0], START_LLA[1]); // MAVROS takes the altitude above the ellipsoid
            set_gp_origin_pub_->publish(origin);
        } else if (!std::isfinite(ref_lat_)) { // No home yet: ArduCopter sets it by itself once it has an origin, ArduPlane only with a GNSS fix
            auto home_request = std::make_shared<CommandLong::Request>();
            home_request->command = 179; // MAV_CMD_DO_SET_HOME
            home_request->param5 = static_cast<float>(START_LLA[0]); // Latitude
            home_request->param6 = static_cast<float>(START_LLA[1]); // Longitude
            home_request->param7 = static_cast<float>(START_LLA[2]); // Altitude
            command_long_client_->async_send_request(home_request);
        }
        // EKF3 uses one source set at a time: select 1 (GNSS) while the GNSS is good, 2 (/odom) otherwise
        const int source_set = gnss_good_ ? 1 : 2;
        if (source_set != ekf3_source_set_) {
            auto source_request = std::make_shared<CommandLong::Request>();
            source_request->command = 42007; // MAV_CMD_SET_EKF_SOURCE_SET
            source_request->param1 = static_cast<float>(source_set);
            command_long_client_->async_send_request(source_request,
                [this, source_set](rclcpp::Client<CommandLong>::SharedFuture future) {
                    if (future.get()->success) { // Otherwise, requested again at the next state message
                        ekf3_source_set_ = source_set;
                        RCLCPP_WARN(this->get_logger(), "EKF3 uses source set %d (%s)", source_set, (source_set == 1) ? "GNSS" : "/odom");
                    }
                });
        }
    }
}

// Callbacks for timers (reentrant group)
void ArdupilotInterface::ardupilot_interface_printout_callback()
{
    std::shared_lock<std::shared_mutex> lock(node_data_mutex_); // Use shared_lock for data reads

    // Once the vehicle is in standby, retrieve for SYSID_THISMAV and MAV_TYPE if they are not already set
    if ((mav_state_ == 3) && ((target_system_id_ == -1) || (mav_type_ == -1))) {
        auto request = std::make_shared<VehicleInfoGet::Request>();
        vehicle_info_client_->async_send_request(request,
            [this](rclcpp::Client<VehicleInfoGet>::SharedFuture future) {
                auto response = future.get();
                std::unique_lock<std::shared_mutex> lock(node_data_mutex_); // Use unique_lock for data writes
                target_system_id_ = response->vehicles[0].sysid; // SYSID_THISMAV
                mav_type_ = response->vehicles[0].type; // MAV_TYPE (1: fixed-wing/vtol, 2: quad)
            });
    }

    auto now = this->get_clock()->now();
    double elapsed_sec = (now - last_offboard_flag_rate_check_time_).seconds();
    double actual_rate = NAN;
    if (elapsed_sec > 0) {
        actual_rate = (offboard_flag_count_ - last_offboard_flag_count_) / elapsed_sec;
    }
    last_offboard_flag_count_.store(offboard_flag_count_.load());
    last_offboard_flag_rate_check_time_ = now;
    RCLCPP_INFO(get_logger(),
                "Vehicle status:\n"
                "  target_system_id: %d\n"
                "  mav_type (1: fw/vtol, 2: quad): %d\n"
                "  mav_state (3: standby, 4: active): %d\n"
                "  armed: %s\n"
                "  ardupilot flight mode: %s\n"
                "  EKF3 source set (1: GNSS, 2: /odom): %d\n"
                "Global position:\n"
                "  lat: %.5f, lon: %.5f,\n"
                "  alt AMSL: %.2f, alt ell: %.2f\n"
                "Local position:\n"
                "  NED pos: %.2f %.2f %.2f\n"
                "  NED vel: %.2f %.2f %.2f\n"
                "  heading: %.2f\n"
                "  ref lat: %.5f, lon: %.5f, alt ell: %.2f\n"
                "Odometry:\n"
                "  ENU position: %.2f %.2f %.2f\n"
                "  quaternion: %.2f %.2f %.2f %.2f\n"
                "  frame vel: %.2f %.2f %.2f\n"
                "  angular_vel: %.2f %.2f %.2f\n"
                "Airspeed:\n"
                "  true_airspeed_m_s: %.2f\n"
                "Current node time:\n"
                "  %.2f seconds\n"
                "Current FSM State:\n"
                "  %s\n"
                "Offboard flag rate:\n"
                "  %.2f Hz\n\n",
                //
                target_system_id_.load(), mav_type_, mav_state_,
                (armed_flag_ ? "true" : "false"),
                ardupilot_mode_.c_str(),
                ekf3_source_set_.load(),
                lat_, lon_, alt_, alt_ellipsoid_,
                x_, y_, z_,
                vx_, vy_, vz_,
                heading_,
                ref_lat_, ref_lon_, ref_alt_,
                position_[0], position_[1], position_[2],
                q_[0], q_[1], q_[2], q_[3],
                velocity_[0], velocity_[1], velocity_[2],
                angular_velocity_[0] * 180.0 / M_PI, angular_velocity_[1] * 180.0 / M_PI, angular_velocity_[2] * 180.0 / M_PI,
                true_airspeed_m_s_,
                this->get_clock()->now().seconds(),
                fsm_state_to_string(aircraft_fsm_state_).c_str(),
                actual_rate
            );
}
void ArdupilotInterface::offboard_flag_callback()
{
    offboard_flag_count_++; // Counter to monitor the rate of the offboard flag (no lock, atomic variable)

    auto msg = autopilot_interface_msgs::msg::OffboardFlag();
    std::shared_lock<std::shared_mutex> lock(node_data_mutex_); // Use shared_lock for data reads
    if (aircraft_fsm_state_ == ArdupilotInterfaceState::OFFBOARD) {
        msg.is_active = true;
        msg.controller_name = active_offboard_controller_name_;
    } else {
        msg.is_active = false;
        msg.controller_name = "";
    }
    offboard_flag_pub_->publish(msg);
}

// Callbacks for non-blocking services (reentrant callback group, active_srv_or_act_flag_ acting as semaphore)
void ArdupilotInterface::set_speed_callback(const std::shared_ptr<autopilot_interface_msgs::srv::SetSpeed::Request> request,
                        std::shared_ptr<autopilot_interface_msgs::srv::SetSpeed::Response> response)
{
    std::shared_lock<std::shared_mutex> lock(node_data_mutex_); // Use shared_lock for data reads
    if (((mav_type_ == 2) && aircraft_fsm_state_ != ArdupilotInterfaceState::MC_HOVER) || ((mav_type_ == 1) && aircraft_fsm_state_ != ArdupilotInterfaceState::FW_CRUISE)) {
        response->message = "Set speed rejected, ArdupilotInterface is not in hover/cruise state";
        RCLCPP_ERROR(this->get_logger(), "%s", response->message.c_str());
        response->success = false;
        return;
    }
    if (active_srv_or_act_flag_.exchange(true)) {
        response->message = "Another service/action is active";
        RCLCPP_ERROR(this->get_logger(), "%s", response->message.c_str());
        response->success = false;
        return;
    }
    auto command_request = std::make_shared<CommandLong::Request>();
    command_request->command = 178; // MAV_CMD_DO_CHANGE_SPEED
    if (mav_type_ == 1) { // Fixed-wing/VTOL
        command_request->param1 = 0.0; // Airspeed
    } else if (mav_type_ == 2) { // Multicopter
        command_request->param1 = 1.0; // Ground Speed
    }
    command_request->param2 = static_cast<float>(request->speed); // The desired speed in m/s
    command_long_client_->async_send_request(command_request, // Asynchronously send the service request
        [this](rclcpp::Client<CommandLong>::SharedFuture future) {
                auto result = future.get(); // Check result asynchronously
                RCLCPP_INFO(this->get_logger(), "set_speed sent, success: %s, result: %d", result->success ? "true" : "false", result->result);
        });
    response->success = true;
    response->message = "set_speed request sent";
    active_srv_or_act_flag_.store(false);
}
void ArdupilotInterface::set_reposition_callback(const std::shared_ptr<autopilot_interface_msgs::srv::SetReposition::Request> request,
                        std::shared_ptr<autopilot_interface_msgs::srv::SetReposition::Response> response)
{
    {
        std::shared_lock<std::shared_mutex> lock(node_data_mutex_); // Use shared_lock for data reads
        if ((mav_type_ == 1) || ((mav_type_ == 2) && !(aircraft_fsm_state_ == ArdupilotInterfaceState::MC_HOVER || aircraft_fsm_state_ == ArdupilotInterfaceState::MC_ORBIT))) {
            response->message = "Set reposition rejected, ArdupilotInterface is not in a quad hover/orbit state (for VTOLs, use /orbit_action)";
            RCLCPP_ERROR(this->get_logger(), "%s", response->message.c_str());
            response->success = false;
            return;
        }
    } // Drop shared_lock for reads
    if (active_srv_or_act_flag_.exchange(true)) {
        response->message = "Another service/action is active";
        RCLCPP_ERROR(this->get_logger(), "%s", response->message.c_str());
        response->success = false;
        return;
    }

    // Change mode to GUIDED if not already (MC_ORBIT is the state for AUTO in an orbit, BRAKE after an Offboard action, etc.)
    auto is_orbiting = [this]() { // Use a lambda to lock the variable on read
        std::shared_lock<std::shared_mutex> lock(node_data_mutex_);
        return aircraft_fsm_state_ == ArdupilotInterfaceState::MC_ORBIT;
    };
    int mode_change_attempts = 0;
    while (is_orbiting()) {
        if (mode_change_attempts++ >= REPOSITION_MODE_RETRIES) {
            response->success = false;
            response->message = "Set reposition failed: could not switch to GUIDED";
            RCLCPP_ERROR(this->get_logger(), "%s", response->message.c_str());
            active_srv_or_act_flag_.store(false); // Release the flag
            return;
        }
        auto set_mode_request = std::make_shared<SetMode::Request>();
        set_mode_request->custom_mode = "GUIDED";
        set_mode_client_->async_send_request(set_mode_request,
            [this](rclcpp::Client<SetMode>::SharedFuture future) {
                if (future.get()->mode_sent) {
                    RCLCPP_INFO(this->get_logger(), "Request mode success");
                    std::unique_lock<std::shared_mutex> lock(node_data_mutex_); // Use unique_lock for data writes
                    aircraft_fsm_state_ = ArdupilotInterfaceState::MC_HOVER;
                } else {
                    RCLCPP_WARN(this->get_logger(), "Request mode failed");
                }
            });
        std::this_thread::sleep_for(std::chrono::milliseconds(REPOSITION_REQ_DELAY_MS)); // Add a small delay between service requests
    }

    std::shared_lock<std::shared_mutex> lock(node_data_mutex_); // Use shared_lock for data reads
    double desired_east = request->east;
    double desired_north = request->north;
    double desired_alt = request->altitude;
    RCLCPP_INFO(this->get_logger(), "New requested reposition East-North %.2f %.2f Alt. %.2f", desired_east, desired_north, desired_alt);
    auto [des_lat, des_lon] = lat_lon_from_cartesian(home_lat_, home_lon_, desired_east, desired_north);
    double distance = NAN, heading = NAN, azi2 = NAN;
    geod.Inverse(lat_, lon_, des_lat, des_lon, distance, heading, azi2);
    double yaw_enu_deg = 90.0 - heading;
    if (yaw_enu_deg > 180.0) {
        yaw_enu_deg -= 360.0;
    } else if (yaw_enu_deg < -180.0) {
        yaw_enu_deg += 360.0;
    }
    double yaw_enu_rad = yaw_enu_deg * M_PI / 180.0;
    for (int i = 0; i < REPOSITION_PUB_RETRIES; ++i) { // Send multiple times for robustness
        auto msg = GlobalPositionTarget();
        msg.header.stamp = this->get_clock()->now();
        msg.coordinate_frame = GlobalPositionTarget::FRAME_GLOBAL_INT; // Altitude in MSL
        msg.type_mask = GlobalPositionTarget::IGNORE_VX | GlobalPositionTarget::IGNORE_VY | GlobalPositionTarget::IGNORE_VZ
                        | GlobalPositionTarget::IGNORE_AFX | GlobalPositionTarget::IGNORE_AFY | GlobalPositionTarget::IGNORE_AFZ; // We only use position and yaw
        msg.latitude = des_lat;
        msg.longitude = des_lon;
        msg.altitude = static_cast<float>(home_alt_ + desired_alt); // home_alt_ in MSL, desired_alt relative to takeoff
        msg.yaw = static_cast<float>(yaw_enu_rad);
        setpoint_pos_pub_->publish(msg);
        std::this_thread::sleep_for(std::chrono::milliseconds(REPOSITION_REQ_DELAY_MS)); // Add a small delay between publishes
    }
    response->success = true;
    response->message = "set_reposition request sent";
    active_srv_or_act_flag_.store(false);
}

// Callbacks for actions (reentrant callback group, to be able to handle_goal and handle_cancel at the same time)
rclcpp_action::GoalResponse ArdupilotInterface::land_handle_goal(const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const autopilot_interface_msgs::action::Land::Goal> goal)
{
    std::shared_lock<std::shared_mutex> lock(node_data_mutex_); // Use shared_lock for data reads
    RCLCPP_INFO(this->get_logger(), "land_handle_goal");
    if (((mav_type_ == 2) && !(aircraft_fsm_state_ == ArdupilotInterfaceState::MC_HOVER || aircraft_fsm_state_ == ArdupilotInterfaceState::MC_ORBIT)) || ((mav_type_ == 1) && aircraft_fsm_state_ != ArdupilotInterfaceState::FW_CRUISE)) {
        RCLCPP_ERROR(this->get_logger(), "Landing rejected, ArdupilotInterface is not in hover/orbit/cruise state");
        return rclcpp_action::GoalResponse::REJECT;
    }
    if (active_srv_or_act_flag_.exchange(true)) {
        RCLCPP_ERROR(this->get_logger(), "Another service/action is active");
        return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}
rclcpp_action::CancelResponse ArdupilotInterface::land_handle_cancel(const std::shared_ptr<rclcpp_action::ServerGoalHandle<autopilot_interface_msgs::action::Land>> goal_handle)
{
    RCLCPP_INFO(this->get_logger(), "land_handle_cancel");
    return rclcpp_action::CancelResponse::ACCEPT;
}
void ArdupilotInterface::land_handle_accepted(const std::shared_ptr<rclcpp_action::ServerGoalHandle<autopilot_interface_msgs::action::Land>> goal_handle)
{
    RCLCPP_INFO(this->get_logger(), "land_handle_accepted");
    const auto goal = goal_handle->get_goal();
    auto result = std::make_shared<autopilot_interface_msgs::action::Land::Result>();
    auto feedback = std::make_shared<autopilot_interface_msgs::action::Land::Feedback>();

    double landing_altitude = goal->landing_altitude;
    double vtol_transition_heading = goal->vtol_transition_heading;

    double pre_landing_loiter_distance = VTOL_LAND_LOITER_DIST;
    double pre_landing_loiter_radius = VTOL_LAND_LOITER_RADIUS;
    double angle_correction_deg = atan(pre_landing_loiter_radius/pre_landing_loiter_distance) * 180.0 / M_PI;
    double temp_home_lat = NAN, temp_home_lon = NAN;
    {
        std::shared_lock<std::shared_mutex> lock(node_data_mutex_);
        temp_home_lat = home_lat_;
        temp_home_lon = home_lon_;
    }
    auto [exit_lat, exit_lon] = lat_lon_from_polar(temp_home_lat, temp_home_lon, pre_landing_loiter_distance, vtol_transition_heading + 180.0);

    bool landing = true;
    uint64_t time_of_last_srv_req_us_ = this->get_clock()->now().nanoseconds() / 1000;  // Convert to microseconds
    rclcpp::Rate landing_loop_rate(ACTION_LOOP_RATE_HZ);
    while (landing) {
        landing_loop_rate.sleep();

        if (goal_handle->is_canceling()) { // Check if there is a cancel request
            abort_action(); // Sets active_srv_or_act_flag_ to false, aircraft_fsm_state_ to MC_ORBIT or FW_CRUISE
            feedback->message = "Canceling landing";
            goal_handle->publish_feedback(feedback);
            result->success = false;
            goal_handle->canceled(result);
            RCLCPP_WARN(this->get_logger(), "Landing canceled");
            return;
        }

        // Snapshot variables overwritten by locked read below
        ArdupilotInterfaceState current_fsm_state = ArdupilotInterfaceState::STARTED;
        int mav_type = 0;
        double lat = NAN, lon = NAN, home_lat = NAN, home_lon = NAN, alt = NAN, home_alt = NAN, heading = NAN;
        {
            std::shared_lock<std::shared_mutex> lock(node_data_mutex_); // Use shared_lock for data reads
            current_fsm_state = aircraft_fsm_state_;
            mav_type = mav_type_;
            lat = lat_; lon = lon_;
            home_lat = home_lat_; home_lon = home_lon_;
            alt = alt_; home_alt = home_alt_;
            heading = heading_;
        }
        uint64_t current_time_us = this->get_clock()->now().nanoseconds() / 1000;  // Convert to microseconds

        // WARNING: this action handle overwrites autopilot parameter RTL_ALT/Q_RTL_ALT thus having consequences across autopilot reboots

        if (mav_type == 2) { // Multicopter
            if (((current_fsm_state == ArdupilotInterfaceState::MC_HOVER) || (current_fsm_state == ArdupilotInterfaceState::MC_ORBIT))
                    && (current_time_us > (time_of_last_srv_req_us_ + sec_to_us(ACTION_REQ_DELAY_SEC)))) {
                RCLCPP_WARN(this->get_logger(), "The Land action handle overwrites autopilot parameter RTL_ALT/Q_RTL_ALT thus having consequences across autopilot reboots");
                auto set_param_request = std::make_shared<ParamSetV2::Request>();
                set_param_request->param_id = "RTL_ALT"; // This is ineffective is the vehicle is already above this altitude
                set_param_request->value.type = 2; // Integer
                set_param_request->value.integer_value = static_cast<int64_t>(landing_altitude*100); // cm
                time_of_last_srv_req_us_ = current_time_us;
                call_service_and_update_fsm<ParamSetV2, autopilot_interface_msgs::action::Land>(
                    set_param_client_, set_param_request, goal_handle,
                    "Request param set", ArdupilotInterfaceState::MC_RTL_PARAM_SET);
            } else if ((current_fsm_state == ArdupilotInterfaceState::MC_RTL_PARAM_SET) && (current_time_us > (time_of_last_srv_req_us_ + sec_to_us(ACTION_REQ_DELAY_SEC)))) {
                auto set_mode_request = std::make_shared<SetMode::Request>();
                set_mode_request->custom_mode = "RTL";
                time_of_last_srv_req_us_ = current_time_us;
                call_service_and_update_fsm<SetMode, autopilot_interface_msgs::action::Land>(
                    set_mode_client_, set_mode_request, goal_handle,
                    "Request mode", ArdupilotInterfaceState::MC_RTL);
            } else if ((current_fsm_state == ArdupilotInterfaceState::MC_RTL) && (current_time_us > (time_of_last_srv_req_us_ + sec_to_us(ACTION_REQ_DELAY_SEC)))) {
                double distance_from_home_in_meters = NAN;
                geod.Inverse(lat, lon, home_lat, home_lon, distance_from_home_in_meters);
                if (distance_from_home_in_meters < MC_LAND_INIT_DIST_THRESH) {
                    auto set_mode_request = std::make_shared<SetMode::Request>();
                    set_mode_request->custom_mode = "GUIDED";
                    time_of_last_srv_req_us_ = current_time_us;
                    call_service_and_update_fsm<SetMode, autopilot_interface_msgs::action::Land>(
                        set_mode_client_, set_mode_request, goal_handle,
                        "Request mode", ArdupilotInterfaceState::MC_RETURNED_READY_TO_LAND);
                }
            } else if ((current_fsm_state == ArdupilotInterfaceState::MC_RETURNED_READY_TO_LAND) && (current_time_us > (time_of_last_srv_req_us_ + sec_to_us(ACTION_REQ_DELAY_SEC)))) {
                auto landing_request = std::make_shared<CommandTOL::Request>();
                time_of_last_srv_req_us_ = current_time_us;
                call_service_and_update_fsm<CommandTOL, autopilot_interface_msgs::action::Land>(
                    landing_client_, landing_request, goal_handle,
                    "Request landing", ArdupilotInterfaceState::MC_LANDING);
            } else if (current_fsm_state == ArdupilotInterfaceState::MC_LANDING && (std::abs(alt - home_alt) < LAND_COMPLETED_ALT_THRESH)) {
                feedback->message = "MC landing completed";
                goal_handle->publish_feedback(feedback);
                std::unique_lock<std::shared_mutex> lock(node_data_mutex_); // Use unique_lock for data writes
                aircraft_fsm_state_ = ArdupilotInterfaceState::LANDED;
                landing = false;
            }
        } else if (mav_type == 1) { // Fixed-wing/VTOL
            if ((current_fsm_state == ArdupilotInterfaceState::FW_CRUISE) && (current_time_us > (time_of_last_srv_req_us_ + sec_to_us(ACTION_REQ_DELAY_SEC)))) {
                auto mission_request = std::make_shared<WaypointPush::Request>();
                mavros_msgs::msg::Waypoint wp1; // Create the first waypoint (dummy)
                wp1.frame = 3;
                wp1.command = 16; // NAV_WAYPOINT
                wp1.is_current = true;
                wp1.autocontinue = true;
                wp1.x_lat = 0.0;
                wp1.y_long = 0.0;
                wp1.z_alt = 0.0;
                mission_request->waypoints.push_back(wp1);
                mavros_msgs::msg::Waypoint wp2; // Create the second waypoint (return near home based on desired heading)
                auto [des_lat, des_lon] = lat_lon_from_polar(home_lat, home_lon, pre_landing_loiter_distance, vtol_transition_heading + 180.0 - angle_correction_deg);
                wp2.frame = 3;
                wp2.command = 16; // MAV_CMD_NAV_WAYPOINT
                wp2.is_current = false;
                wp2.autocontinue = true;
                wp2.x_lat = des_lat;
                wp2.y_long = des_lon;
                wp2.z_alt = VTOL_LAND_LOITER_ALT;
                mission_request->waypoints.push_back(wp2);
                mavros_msgs::msg::Waypoint wp3; // Create the third waypoint (loiter descend)
                wp3.frame = 3;
                wp3.command = 17; // NAV_LOITER_UNLIM
                wp3.is_current = false;
                wp3.autocontinue = true;
                wp3.param3 = static_cast<float>(pre_landing_loiter_radius);
                wp3.x_lat = des_lat;
                wp3.y_long = des_lon;
                wp3.z_alt = landing_altitude;
                mission_request->waypoints.push_back(wp3);
                time_of_last_srv_req_us_ = current_time_us;
                call_service_and_update_fsm<WaypointPush, autopilot_interface_msgs::action::Land>(
                    wp_push_client_, mission_request, goal_handle,
                    "Request mission upload", ArdupilotInterfaceState::VTOL_LANDING_MISSION_UPLOADED);
            } else if ((current_fsm_state == ArdupilotInterfaceState::VTOL_LANDING_MISSION_UPLOADED) && (current_time_us > (time_of_last_srv_req_us_ + sec_to_us(ACTION_REQ_DELAY_SEC)))) {
                auto set_current_request = std::make_shared<WaypointSetCurrent::Request>();
                set_current_request->wp_seq = 1;
                time_of_last_srv_req_us_ = current_time_us;
                call_service_and_update_fsm<WaypointSetCurrent, autopilot_interface_msgs::action::Land>(
                    set_wp_client_, set_current_request, goal_handle,
                    "Request to set current waypoint ", ArdupilotInterfaceState::VTOL_LANDING_MISSION_WP_SET);
            } else if ((current_fsm_state == ArdupilotInterfaceState::VTOL_LANDING_MISSION_WP_SET) && (current_time_us > (time_of_last_srv_req_us_ + sec_to_us(ACTION_REQ_DELAY_SEC)))) {
                auto set_mode_request = std::make_shared<SetMode::Request>();
                set_mode_request->custom_mode = "AUTO";
                time_of_last_srv_req_us_ = current_time_us;
                call_service_and_update_fsm<SetMode, autopilot_interface_msgs::action::Land>(
                    set_mode_client_, set_mode_request, goal_handle,
                    "Request mode", ArdupilotInterfaceState::VTOL_LANDING_AUTO_MODE);
            } else if ((current_fsm_state == ArdupilotInterfaceState::VTOL_LANDING_AUTO_MODE) && (current_time_us > (time_of_last_srv_req_us_ + sec_to_us(ACTION_REQ_DELAY_SEC)))) {
                auto command_request = std::make_shared<CommandLong::Request>();
                command_request->command = 300; // MAV_CMD_MISSION_START
                time_of_last_srv_req_us_ = current_time_us;
                call_service_and_update_fsm<CommandLong, autopilot_interface_msgs::action::Land>(
                    command_long_client_, command_request, goal_handle,
                    "Request mission start", ArdupilotInterfaceState::VTOL_LANDING_READY_FOR_QRTL);
            } else if ((current_fsm_state == ArdupilotInterfaceState::VTOL_LANDING_READY_FOR_QRTL) && (current_time_us > (time_of_last_srv_req_us_ + sec_to_us(ACTION_REQ_DELAY_SEC)))) {
                double distance_from_exit_in_meters = NAN;
                geod.Inverse(lat, lon, exit_lat, exit_lon, distance_from_exit_in_meters);
                double heading_error = std::fmod(std::fmod(heading - vtol_transition_heading + 180.0, 360.0) + 360.0, 360.0) - 180.0; // wraps to [-180, 180)
                if ((distance_from_exit_in_meters < VTOL_LAND_LOITER_EXIT_DIST_THRESH) && (std::abs(alt - (home_alt + landing_altitude)) < VTOL_LAND_LOITER_EXIT_ALT_THRESH)
                        && (std::abs(heading_error) < VTOL_LAND_LOITER_EXIT_HEADING_THRESH)) { // Meet exit thresholds to start QRTL
                    RCLCPP_WARN(this->get_logger(), "The Land action handle overwrites autopilot parameter RTL_ALT/Q_RTL_ALT thus having consequences across autopilot reboots");
                    auto set_param_request = std::make_shared<ParamSetV2::Request>();
                    set_param_request->param_id = "Q_RTL_ALT";
                    set_param_request->value.type = 2; // Integer
                    set_param_request->value.integer_value = static_cast<int64_t>(landing_altitude);
                    time_of_last_srv_req_us_ = current_time_us;
                    call_service_and_update_fsm<ParamSetV2, autopilot_interface_msgs::action::Land>(
                        set_param_client_, set_param_request, goal_handle,
                        "Request param set", ArdupilotInterfaceState::VTOL_QRTL_PARAM_SET);
                }
            } else if ((current_fsm_state == ArdupilotInterfaceState::VTOL_QRTL_PARAM_SET) && (current_time_us > (time_of_last_srv_req_us_ + sec_to_us(ACTION_REQ_DELAY_SEC)))) {
                auto set_mode_request = std::make_shared<SetMode::Request>();
                set_mode_request->custom_mode = "QRTL";
                time_of_last_srv_req_us_ = current_time_us;
                call_service_and_update_fsm<SetMode, autopilot_interface_msgs::action::Land>(
                    set_mode_client_, set_mode_request, goal_handle,
                    "Request mode", ArdupilotInterfaceState::VTOL_QRTL);
            } else if ((current_fsm_state == ArdupilotInterfaceState::VTOL_QRTL) && (std::abs(alt - home_alt) < LAND_COMPLETED_ALT_THRESH)) {
                feedback->message = "VTOL QRTL completed";
                goal_handle->publish_feedback(feedback);
                std::unique_lock<std::shared_mutex> lock(node_data_mutex_); // Use unique_lock for data writes
                aircraft_fsm_state_ = ArdupilotInterfaceState::LANDED;
                landing = false;
            }
        }
    }
    result->success = true;
    goal_handle->succeed(result);
    active_srv_or_act_flag_.store(false);
    return;
}
//
rclcpp_action::GoalResponse ArdupilotInterface::offboard_handle_goal(const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const autopilot_interface_msgs::action::Offboard::Goal> goal)
{
    std::shared_lock<std::shared_mutex> lock(node_data_mutex_); // Use shared_lock for data reads
    RCLCPP_INFO(this->get_logger(), "offboard_handle_goal");
    if (mav_type_ == 1) {
        RCLCPP_ERROR(this->get_logger(), "Offboard (GUIDED mode) rejected, not supported for ArduPlane VTOLs");
        return rclcpp_action::GoalResponse::REJECT;
    }
    if ((mav_type_ == 2) && !(aircraft_fsm_state_ == ArdupilotInterfaceState::MC_HOVER || aircraft_fsm_state_ == ArdupilotInterfaceState::MC_ORBIT)) {
        RCLCPP_ERROR(this->get_logger(), "Offboard (GUIDED mode) rejected, ArdupilotInterface is not in hover/orbit");
        return rclcpp_action::GoalResponse::REJECT;
    }
    if (goal->max_duration_sec <= 0.0) {
        RCLCPP_ERROR(this->get_logger(), "Offboard (GUIDED mode) rejected, max_duration_sec must be positive");
        return rclcpp_action::GoalResponse::REJECT;
    }
    if (active_srv_or_act_flag_.exchange(true)) {
        RCLCPP_ERROR(this->get_logger(), "Another service/action is active");
        return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}
rclcpp_action::CancelResponse ArdupilotInterface::offboard_handle_cancel(const std::shared_ptr<rclcpp_action::ServerGoalHandle<autopilot_interface_msgs::action::Offboard>> goal_handle)
{
    RCLCPP_INFO(this->get_logger(), "offboard_handle_cancel");
    return rclcpp_action::CancelResponse::ACCEPT;
}
void ArdupilotInterface::offboard_handle_accepted(const std::shared_ptr<rclcpp_action::ServerGoalHandle<autopilot_interface_msgs::action::Offboard>> goal_handle)
{
    RCLCPP_INFO(this->get_logger(), "offboard_handle_accepted");
    const auto goal = goal_handle->get_goal();
    auto result = std::make_shared<autopilot_interface_msgs::action::Offboard::Result>();
    auto feedback = std::make_shared<autopilot_interface_msgs::action::Offboard::Feedback>();

    std::string requested_controller = goal->controller_name;
    double max_duration_sec = goal->max_duration_sec;

    offboard_flag_count_ = 0;
    bool offboarding = true;
    uint64_t time_of_offboard_start_us = UNSET_TIME_US;
    rclcpp::Rate offboard_loop_rate(ACTION_LOOP_RATE_HZ);
    while (offboarding) {
        offboard_loop_rate.sleep();

        int mav_type = 0;
        std::string ardupilot_mode;
        {
            std::shared_lock<std::shared_mutex> lock(node_data_mutex_);
            mav_type = mav_type_;
            ardupilot_mode = ardupilot_mode_;
        }

        if (goal_handle->is_canceling()) { // Check if there is a cancel request
            abort_action(); // Sets active_srv_or_act_flag_ to false, aircraft_fsm_state_ to MC_ORBIT or FW_CRUISE
            feedback->message = "Canceling offboard (GUIDED mode)";
            goal_handle->publish_feedback(feedback);
            result->success = false;
            goal_handle->canceled(result);
            RCLCPP_WARN(this->get_logger(), "Offboard (GUIDED mode) canceled");
            return;
        }

        uint64_t current_time_us = this->get_clock()->now().nanoseconds() / 1000;  // Convert to microseconds
        if (time_of_offboard_start_us == UNSET_TIME_US) {
            // This is only sent once but it could be implemented with a FSM to verify the mode is changed
            auto set_mode_request = std::make_shared<SetMode::Request>();
            set_mode_request->custom_mode = "GUIDED";
            set_mode_client_->async_send_request(set_mode_request,
                [this](rclcpp::Client<SetMode>::SharedFuture future) {
                    if (future.get()->mode_sent) {
                        RCLCPP_INFO(this->get_logger(), "Request mode success");
                    } else {
                        RCLCPP_WARN(this->get_logger(), "Request mode failed");
                    }
                });
            {
                std::unique_lock<std::shared_mutex> lock(node_data_mutex_); // Reading data written by subs but also writing the FSM state
                aircraft_fsm_state_ = ArdupilotInterfaceState::OFFBOARD;
                active_offboard_controller_name_ = requested_controller;
            }
            feedback->message = "Offboarding (GUIDED mode) with controller: " + requested_controller;
            goal_handle->publish_feedback(feedback);
            time_of_offboard_start_us = current_time_us;
            feedback->message = "Starting offboard control at t=" + std::to_string(time_of_offboard_start_us) + " us";
            goal_handle->publish_feedback(feedback);
        }
        if (!ardupilot_mode.empty() && ardupilot_mode != "GUIDED" && (current_time_us >= (time_of_offboard_start_us + sec_to_us(std::min(OFFBOARD_GUIDED_CONFIRMATION_GRACE_SEC, max_duration_sec))))) {
            // Put ardupilot_interface in MC_ORBIT or FW_CRUISE if ArduPilot is not in GUIDED mode during an Offboard action
            // I.e., a pilot triggered a mode switch from the RC or ArduPilot rejected GUIDED mode
            // Note: Do not call abort_action() here, its BRAKE/LOITER request would overwrite the mode the RC or the GCS just selected
            {
                std::unique_lock<std::shared_mutex> lock(node_data_mutex_); // Use unique_lock for data writes
                if (mav_type == 2) { // Multicopter
                    aircraft_fsm_state_ = ArdupilotInterfaceState::MC_ORBIT; // MC_ORBIT, not MC_HOVER, so the next set_reposition request GUIDED before sending its setpoint
                } else if (mav_type == 1) { // Fixed-wing/VTOL
                    aircraft_fsm_state_ = ArdupilotInterfaceState::FW_CRUISE;
                }
            }
            feedback->message = "Exiting offboard (GUIDED mode) control at t=" + std::to_string(current_time_us) + "us, flight mode is " + ardupilot_mode;
            goal_handle->publish_feedback(feedback);
            result->success = false;
            goal_handle->abort(result);
            RCLCPP_WARN(this->get_logger(), "Offboard (GUIDED mode) aborted, flight mode is %s", ardupilot_mode.c_str());
            active_srv_or_act_flag_.store(false);
            return;
        }
        if (current_time_us >= (time_of_offboard_start_us + sec_to_us(max_duration_sec))) {
            time_of_offboard_start_us = UNSET_TIME_US;
            offboarding = false;
            // This is only sent once but it could be implemented with a FSM to verify the mode is changed
            auto set_mode_request = std::make_shared<SetMode::Request>();
            if (mav_type == 2) { // Multicopter
                set_mode_request->custom_mode = "BRAKE";
            } else if (mav_type == 1) { // Fixed-wing/VTOL
                set_mode_request->custom_mode = "LOITER";
            }
            set_mode_client_->async_send_request(set_mode_request,
                [this](rclcpp::Client<SetMode>::SharedFuture future) {
                    if (future.get()->mode_sent) {
                        RCLCPP_INFO(this->get_logger(), "Request mode success");
                    } else {
                        RCLCPP_WARN(this->get_logger(), "Request mode failed");
                    }
                });
            {
                std::unique_lock<std::shared_mutex> lock(node_data_mutex_); // Reading data written by subs but also writing the FSM state
                if (mav_type == 2) { // Multicopter
                    aircraft_fsm_state_ = ArdupilotInterfaceState::MC_ORBIT; // MC_ORBIT, not MC_HOVER, so the next set_reposition request GUIDED before sending its setpoint
                } else if (mav_type == 1) { // Fixed-wing/VTOL
                    aircraft_fsm_state_ = ArdupilotInterfaceState::FW_CRUISE;
                }
            }
            feedback->message = "Exiting offboard (GUIDED mode) control at t=" + std::to_string(current_time_us) + "us, entering LOITER mode";
            goal_handle->publish_feedback(feedback);
        }
    }
    result->success = true;
    goal_handle->succeed(result);
    active_srv_or_act_flag_.store(false);
    return;
}
//
rclcpp_action::GoalResponse ArdupilotInterface::orbit_handle_goal(const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const autopilot_interface_msgs::action::Orbit::Goal> goal)
{
    std::shared_lock<std::shared_mutex> lock(node_data_mutex_); // Use shared_lock for data reads
    RCLCPP_INFO(this->get_logger(), "orbit_handle_goal");
    if (((mav_type_ == 2) && !(aircraft_fsm_state_ == ArdupilotInterfaceState::MC_HOVER || aircraft_fsm_state_ == ArdupilotInterfaceState::MC_ORBIT)) || ((mav_type_ == 1) && aircraft_fsm_state_ != ArdupilotInterfaceState::FW_CRUISE)) {
        RCLCPP_ERROR(this->get_logger(), "Orbit rejected, ArdupilotInterface is not in hover/orbit/cruise state");
        return rclcpp_action::GoalResponse::REJECT;
    }
    if (active_srv_or_act_flag_.exchange(true)) {
        RCLCPP_ERROR(this->get_logger(), "Another service/action is active");
        return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}
rclcpp_action::CancelResponse ArdupilotInterface::orbit_handle_cancel(const std::shared_ptr<rclcpp_action::ServerGoalHandle<autopilot_interface_msgs::action::Orbit>> goal_handle)
{
    RCLCPP_INFO(this->get_logger(), "orbit_handle_cancel");
    return rclcpp_action::CancelResponse::ACCEPT;
}
void ArdupilotInterface::orbit_handle_accepted(const std::shared_ptr<rclcpp_action::ServerGoalHandle<autopilot_interface_msgs::action::Orbit>> goal_handle)
{
    RCLCPP_INFO(this->get_logger(), "orbit_handle_accepted");
    const auto goal = goal_handle->get_goal();
    auto result = std::make_shared<autopilot_interface_msgs::action::Orbit::Result>();
    auto feedback = std::make_shared<autopilot_interface_msgs::action::Orbit::Feedback>();

    double desired_east = goal->east;
    double desired_north = goal->north;
    double desired_alt = goal->altitude;
    double desired_r = goal->radius;

    RCLCPP_INFO(this->get_logger(), "New requested orbit East-North %.2f %.2f Alt. %.2f Radius %.2f", desired_east, desired_north, desired_alt, desired_r);

    bool orbiting = true;
    uint64_t time_of_last_srv_req_us_ = this->get_clock()->now().nanoseconds() / 1000;  // Convert to microseconds
    rclcpp::Rate orbit_loop_rate(ACTION_LOOP_RATE_HZ);
    while (orbiting) {
        orbit_loop_rate.sleep();

        if (goal_handle->is_canceling()) { // Check if there is a cancel request
            abort_action(); // Sets active_srv_or_act_flag_ to false, aircraft_fsm_state_ to MC_ORBIT or FW_CRUISE
            feedback->message = "Canceling orbit";
            goal_handle->publish_feedback(feedback);
            result->success = false;
            goal_handle->canceled(result);
            RCLCPP_WARN(this->get_logger(), "Orbit canceled");
            return;
        }

        // Snapshot variables overwritten by locked read below
        ArdupilotInterfaceState current_fsm_state = ArdupilotInterfaceState::STARTED;
        int mav_type = 0;
        double home_lat = NAN, home_lon = NAN;
        {
            std::shared_lock<std::shared_mutex> lock(node_data_mutex_); // Use shared_lock for data reads
            current_fsm_state = aircraft_fsm_state_;
            mav_type = mav_type_;
            home_lat = home_lat_; home_lon = home_lon_;
        }
        uint64_t current_time_us = this->get_clock()->now().nanoseconds() / 1000;  // Convert to microseconds

        if (mav_type == 2) { // Multicopter
            if (((current_fsm_state == ArdupilotInterfaceState::MC_HOVER) || (current_fsm_state == ArdupilotInterfaceState::MC_ORBIT))
                    && (current_time_us > (time_of_last_srv_req_us_ + sec_to_us(ACTION_REQ_DELAY_SEC)))) {
                RCLCPP_WARN(this->get_logger(), "For multicopters only, the Orbit action handle overwrites autopilot parameter CIRCLE_RATE thus having consequences across autopilot reboots");
                auto set_param_request = std::make_shared<ParamSetV2::Request>(); // Set the circle angular rate so the tangential speed matches MC_ORBIT_SPEED_MS (v = omega * r)
                set_param_request->param_id = "CIRCLE_RATE";
                set_param_request->value.type = 3; // Double
                set_param_request->value.double_value = std::clamp(
                    (MC_ORBIT_SPEED_MS / std::max(1.0, std::abs(desired_r))) * (180.0 / M_PI), // CIRCLE_RATE is in deg/s; its sign is overridden by the direction encoded in the LOITER_TURNS radius below
                    1.0, 90.0); // Clamp to the parameter's valid range
                time_of_last_srv_req_us_ = current_time_us;
                call_service_and_update_fsm<ParamSetV2, autopilot_interface_msgs::action::Orbit>(
                    set_param_client_, set_param_request, goal_handle,
                    "Request param set", ArdupilotInterfaceState::MC_ORBIT_RATE_PARAM_SET);
            } else if ((current_fsm_state == ArdupilotInterfaceState::MC_ORBIT_RATE_PARAM_SET) && (current_time_us > (time_of_last_srv_req_us_ + sec_to_us(ACTION_REQ_DELAY_SEC)))) {
                auto mission_request = std::make_shared<WaypointPush::Request>();
                mavros_msgs::msg::Waypoint wp1; // Create the first waypoint (dummy)
                wp1.frame = 3;
                wp1.command = 16; // NAV_WAYPOINT
                wp1.is_current = true;
                wp1.autocontinue = true;
                wp1.x_lat = 0.0;
                wp1.y_long = 0.0;
                wp1.z_alt = 0.0;
                mission_request->waypoints.push_back(wp1);
                auto [center_lat, center_lon] = lat_lon_from_cartesian(home_lat, home_lon, desired_east, desired_north);
                mavros_msgs::msg::Waypoint wp_roi; // Waypoint to lock nose to center, including during the transit to the circle's edge
                wp_roi.frame = 3;
                wp_roi.command = 195; // MAV_CMD_DO_SET_ROI_LOCATION
                wp_roi.is_current = false;
                wp_roi.autocontinue = true;
                wp_roi.x_lat = center_lat; // Param 5
                wp_roi.y_long = center_lon; // Param 6
                wp_roi.z_alt = 0.0;
                mission_request->waypoints.push_back(wp_roi);
                mavros_msgs::msg::Waypoint wp_circle;
                wp_circle.frame = 3;
                wp_circle.command = 18; // MAV_CMD_NAV_LOITER_TURNS
                wp_circle.is_current = false;
                wp_circle.autocontinue = true;
                wp_circle.param1 = 255.0; // Number of turns, capped at 255; the DO_JUMP below re-enters this item to orbit until preempted
                wp_circle.param3 = static_cast<float>(desired_r); // Radius in m (positive: CW, negative: CCW)
                wp_circle.x_lat = center_lat;
                wp_circle.y_long = center_lon;
                wp_circle.z_alt = desired_alt;
                mission_request->waypoints.push_back(wp_circle);
                mavros_msgs::msg::Waypoint wp_jump; // Jump waypoint (to loop forever)
                wp_jump.frame = 2; // MAV_FRAME_MISSION
                wp_jump.command = 177; // MAV_CMD_DO_JUMP
                wp_jump.is_current = false;
                wp_jump.autocontinue = true;
                wp_jump.param1 = 2.0; // Sequence number to jump to (2 is the LOITER_TURNS item, skipping dummy (0) and ROI (1))
                wp_jump.param2 = -1.0; // Repeat count (-1 = infinite)
                mission_request->waypoints.push_back(wp_jump);
                time_of_last_srv_req_us_ = current_time_us;
                call_service_and_update_fsm<WaypointPush, autopilot_interface_msgs::action::Orbit>(
                    wp_push_client_, mission_request, goal_handle,
                    "Request mission upload", ArdupilotInterfaceState::MC_ORBIT_MISSION_UPLOADED);
            } else if ((current_fsm_state == ArdupilotInterfaceState::MC_ORBIT_MISSION_UPLOADED) && (current_time_us > (time_of_last_srv_req_us_ + sec_to_us(ACTION_REQ_DELAY_SEC)))) {
                auto set_current_request = std::make_shared<WaypointSetCurrent::Request>();
                set_current_request->wp_seq = 1;
                time_of_last_srv_req_us_ = current_time_us;
                call_service_and_update_fsm<WaypointSetCurrent, autopilot_interface_msgs::action::Orbit>(
                    set_wp_client_, set_current_request, goal_handle,
                    "Requesting to set current waypoint", ArdupilotInterfaceState::MC_ORBIT_MISSION_WP_SET); 
            } else if ((current_fsm_state == ArdupilotInterfaceState::MC_ORBIT_MISSION_WP_SET) && (current_time_us > (time_of_last_srv_req_us_ + sec_to_us(ACTION_REQ_DELAY_SEC)))) {
                auto set_mode_request = std::make_shared<SetMode::Request>();
                set_mode_request->custom_mode = "AUTO";
                time_of_last_srv_req_us_ = current_time_us;
                call_service_and_update_fsm<SetMode, autopilot_interface_msgs::action::Orbit>(
                    set_mode_client_, set_mode_request, goal_handle,
                    "Request mode", ArdupilotInterfaceState::MC_ORBIT_AUTO_MODE);
            } else if ((current_fsm_state == ArdupilotInterfaceState::MC_ORBIT_AUTO_MODE) && (current_time_us > (time_of_last_srv_req_us_ + sec_to_us(ACTION_REQ_DELAY_SEC)))) {
                auto command_request = std::make_shared<CommandLong::Request>();
                command_request->command = 300; // MAV_CMD_MISSION_START
                time_of_last_srv_req_us_ = current_time_us;
                call_service_and_update_fsm<CommandLong, autopilot_interface_msgs::action::Orbit>(
                    command_long_client_, command_request, goal_handle,
                    "Request mission start", ArdupilotInterfaceState::MC_ORBIT_TRANSFER);
            } else if ((current_fsm_state == ArdupilotInterfaceState::MC_ORBIT_TRANSFER) && (current_time_us > (time_of_last_srv_req_us_ + sec_to_us(ACTION_REQ_DELAY_SEC)))) {
                feedback->message = "MC orbit completed";
                goal_handle->publish_feedback(feedback);
                std::unique_lock<std::shared_mutex> lock(node_data_mutex_); // Use unique_lock for data writes
                aircraft_fsm_state_ = ArdupilotInterfaceState::MC_ORBIT;
                orbiting = false;
            }
        } else if (mav_type == 1) { // Fixed-wing/VTOL
            if ((current_fsm_state == ArdupilotInterfaceState::FW_CRUISE) && (current_time_us > (time_of_last_srv_req_us_ + sec_to_us(ACTION_REQ_DELAY_SEC)))) {
                auto mission_request = std::make_shared<WaypointPush::Request>();
                mavros_msgs::msg::Waypoint wp1; // Create the first waypoint (dummy)
                wp1.frame = 3;
                wp1.command = 16; // NAV_WAYPOINT
                wp1.is_current = true;
                wp1.autocontinue = true;
                wp1.x_lat = 0.0;
                wp1.y_long = 0.0;
                wp1.z_alt = 0.0;
                mission_request->waypoints.push_back(wp1);
                mavros_msgs::msg::Waypoint wp2; // Create the second waypoint (loiter)
                auto [des_lat, des_lon] = lat_lon_from_cartesian(home_lat, home_lon, desired_east, desired_north);
                wp2.frame = 3;
                wp2.command = 17; // NAV_LOITER_UNLIM
                wp2.is_current = false;
                wp2.autocontinue = true;
                wp2.param3 = static_cast<float>(desired_r);
                wp2.x_lat = des_lat;
                wp2.y_long = des_lon;
                wp2.z_alt = desired_alt;
                mission_request->waypoints.push_back(wp2);
                time_of_last_srv_req_us_ = current_time_us;
                call_service_and_update_fsm<WaypointPush, autopilot_interface_msgs::action::Orbit>(
                    wp_push_client_, mission_request, goal_handle,
                    "Request mission upload", ArdupilotInterfaceState::VTOL_ORBIT_MISSION_UPLOADED);
            } else if ((current_fsm_state == ArdupilotInterfaceState::VTOL_ORBIT_MISSION_UPLOADED) && (current_time_us > (time_of_last_srv_req_us_ + sec_to_us(ACTION_REQ_DELAY_SEC)))) {
                auto set_current_request = std::make_shared<WaypointSetCurrent::Request>();
                set_current_request->wp_seq = 1;
                time_of_last_srv_req_us_ = current_time_us;
                call_service_and_update_fsm<WaypointSetCurrent, autopilot_interface_msgs::action::Orbit>(
                    set_wp_client_, set_current_request, goal_handle,
                    "Request to set current waypoint", ArdupilotInterfaceState::VTOL_ORBIT_MISSION_WP_SET);
            } else if ((current_fsm_state == ArdupilotInterfaceState::VTOL_ORBIT_MISSION_WP_SET) && (current_time_us > (time_of_last_srv_req_us_ + sec_to_us(ACTION_REQ_DELAY_SEC)))) {
                auto set_mode_request = std::make_shared<SetMode::Request>();
                set_mode_request->custom_mode = "AUTO";
                time_of_last_srv_req_us_ = current_time_us;
                call_service_and_update_fsm<SetMode, autopilot_interface_msgs::action::Orbit>(
                    set_mode_client_, set_mode_request, goal_handle,
                    "Request mode", ArdupilotInterfaceState::VTOL_ORBIT_AUTO_MODE);
            } else if ((current_fsm_state == ArdupilotInterfaceState::VTOL_ORBIT_AUTO_MODE) && (current_time_us > (time_of_last_srv_req_us_ + sec_to_us(ACTION_REQ_DELAY_SEC)))) {
                auto command_request = std::make_shared<CommandLong::Request>();
                command_request->command = 300; // MAV_CMD_MISSION_START
                time_of_last_srv_req_us_ = current_time_us;
                call_service_and_update_fsm<CommandLong, autopilot_interface_msgs::action::Orbit>(
                    command_long_client_, command_request, goal_handle,
                    "Request mission start", ArdupilotInterfaceState::VTOL_ORBIT_MISSION_COMPLETED);
            } else if ((current_fsm_state == ArdupilotInterfaceState::VTOL_ORBIT_MISSION_COMPLETED) && (current_time_us > (time_of_last_srv_req_us_ + sec_to_us(ACTION_REQ_DELAY_SEC)))) {
                feedback->message = "VTOL orbit action completed";
                goal_handle->publish_feedback(feedback);
                std::unique_lock<std::shared_mutex> lock(node_data_mutex_); // Use unique_lock for data writes
                aircraft_fsm_state_ = ArdupilotInterfaceState::FW_CRUISE;
                orbiting = false;
            }
        }
    }
    result->success = true;
    goal_handle->succeed(result);
    active_srv_or_act_flag_.store(false);
    return;
}
//
rclcpp_action::GoalResponse ArdupilotInterface::takeoff_handle_goal(const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const autopilot_interface_msgs::action::Takeoff::Goal> goal)
{
    std::unique_lock<std::shared_mutex> lock(node_data_mutex_); // Use unique_lock for data writes
    RCLCPP_INFO(this->get_logger(), "takeoff_handle_goal");
    if (aircraft_fsm_state_ != ArdupilotInterfaceState::STARTED) {
        RCLCPP_ERROR(this->get_logger(), "Takeoff rejected, ArdupilotInterface is not in STARTED state");
        return rclcpp_action::GoalResponse::REJECT;
    }
    if (mav_state_ != 3) {
        RCLCPP_ERROR(this->get_logger(), "Takeoff rejected, mav_state_ is not standby");
        return rclcpp_action::GoalResponse::REJECT;
    }
    if (!std::isfinite(lat_) || !std::isfinite(lon_) || (lat_ == 0.0 && lon_ == 0.0)) { // Needs a global position; until then ArduPilot sends 0, 0
        RCLCPP_ERROR(this->get_logger(), "Takeoff rejected, no global position to save as home");
        return rclcpp_action::GoalResponse::REJECT;
    }
    if (active_srv_or_act_flag_.exchange(true)) {
        RCLCPP_ERROR(this->get_logger(), "Another service/action is active");
        return rclcpp_action::GoalResponse::REJECT;
    }
    home_lat_ = lat_;
    home_lon_ = lon_;
    home_alt_ = alt_;
    RCLCPP_WARN(this->get_logger(), "Saved home_lat_: %.5f, home_lon_ %.5f, home_alt_ %.2f", home_lat_, home_lon_, home_alt_);
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}
rclcpp_action::CancelResponse ArdupilotInterface::takeoff_handle_cancel(const std::shared_ptr<rclcpp_action::ServerGoalHandle<autopilot_interface_msgs::action::Takeoff>> goal_handle)
{
    RCLCPP_INFO(this->get_logger(), "takeoff_handle_cancel");
    return rclcpp_action::CancelResponse::ACCEPT;
}
void ArdupilotInterface::takeoff_handle_accepted(const std::shared_ptr<rclcpp_action::ServerGoalHandle<autopilot_interface_msgs::action::Takeoff>> goal_handle)
{
    RCLCPP_INFO(this->get_logger(), "takeoff_handle_accepted");
    const auto goal = goal_handle->get_goal();
    auto result = std::make_shared<autopilot_interface_msgs::action::Takeoff::Result>();
    auto feedback = std::make_shared<autopilot_interface_msgs::action::Takeoff::Feedback>();

    double takeoff_altitude = goal->takeoff_altitude;
    // double vtol_transition_heading = goal->vtol_transition_heading; // Heading is handled by ArduPilot's Q_WVANE_ENABLE
    double vtol_loiter_north = goal->vtol_loiter_north;
    double vtol_loiter_east = goal->vtol_loiter_east;
    double vtol_loiter_alt = goal->vtol_loiter_alt;

    bool taking_off = true;
    uint64_t time_of_last_srv_req_us_ = this->get_clock()->now().nanoseconds() / 1000;  // Convert to microseconds
    rclcpp::Rate takeoff_loop_rate(ACTION_LOOP_RATE_HZ);
    while (taking_off) {
        takeoff_loop_rate.sleep();

        if (goal_handle->is_canceling()) { // Check if there is a cancel request
            abort_action(); // Sets active_srv_or_act_flag_ to false, aircraft_fsm_state_ to MC_ORBIT or FW_CRUISE
            feedback->message = "Canceling takeoff";
            goal_handle->publish_feedback(feedback);
            result->success = false;
            goal_handle->canceled(result);
            RCLCPP_WARN(this->get_logger(), "Takeoff canceled");
            return;
        }

        // Snapshot variables overwritten by locked read below
        ArdupilotInterfaceState current_fsm_state = ArdupilotInterfaceState::STARTED;
        int mav_type = 0;
        double alt = NAN, home_alt = NAN, home_lat = NAN, home_lon = NAN;
        {
            std::shared_lock<std::shared_mutex> lock(node_data_mutex_); // Use shared_lock for data reads
            current_fsm_state = aircraft_fsm_state_;
            mav_type = mav_type_;
            alt = alt_; home_alt = home_alt_;
            home_lat = home_lat_; home_lon = home_lon_;
        }
        uint64_t current_time_us = this->get_clock()->now().nanoseconds() / 1000;  // Convert to microseconds

        if (mav_type == 2) { // Multicopter
            if ((current_fsm_state == ArdupilotInterfaceState::STARTED) && (current_time_us > (time_of_last_srv_req_us_ + sec_to_us(ACTION_REQ_DELAY_SEC)))) {
                auto set_mode_request = std::make_shared<SetMode::Request>();
                set_mode_request->custom_mode = "GUIDED";
                time_of_last_srv_req_us_ = current_time_us;
                call_service_and_update_fsm<SetMode, autopilot_interface_msgs::action::Takeoff>(
                    set_mode_client_, set_mode_request, goal_handle,
                    "Request mode", ArdupilotInterfaceState::GUIDED_PRETAKEOFF);
            } else if ((current_fsm_state == ArdupilotInterfaceState::GUIDED_PRETAKEOFF) && (current_time_us > (time_of_last_srv_req_us_ + sec_to_us(ACTION_REQ_DELAY_SEC)))) {
                auto arm_request = std::make_shared<CommandBool::Request>();
                arm_request->value = true;
                time_of_last_srv_req_us_ = current_time_us;
                call_service_and_update_fsm<CommandBool, autopilot_interface_msgs::action::Takeoff>(
                    arming_client_, arm_request, goal_handle,
                    "Request arm", ArdupilotInterfaceState::ARMED);
            } else if ((current_fsm_state == ArdupilotInterfaceState::ARMED) && (current_time_us > (time_of_last_srv_req_us_ + sec_to_us(ACTION_REQ_DELAY_SEC)))) {
                auto takeoff_request = std::make_shared<CommandTOL::Request>();
                takeoff_request->altitude = static_cast<float>(takeoff_altitude);
                time_of_last_srv_req_us_ = current_time_us;
                call_service_and_update_fsm<CommandTOL, autopilot_interface_msgs::action::Takeoff>(
                    takeoff_client_, takeoff_request, goal_handle,
                    "Request takeoff", ArdupilotInterfaceState::MC_HOVER);
            } else if (current_fsm_state == ArdupilotInterfaceState::MC_HOVER) {
                if ((alt - home_alt) > MC_TAKEOFF_COMPLETED_RATIO * takeoff_altitude) {
                    feedback->message = "MC takeoff completed";
                    goal_handle->publish_feedback(feedback);
                    taking_off = false;
                }
            }
        } else if (mav_type == 1) { // Fixed-wing/VTOL
            if ((current_fsm_state == ArdupilotInterfaceState::STARTED) && (current_time_us > (time_of_last_srv_req_us_ + sec_to_us(ACTION_REQ_DELAY_SEC)))) {
                auto set_mode_request = std::make_shared<SetMode::Request>();
                set_mode_request->custom_mode = "QLOITER";
                time_of_last_srv_req_us_ = current_time_us;
                call_service_and_update_fsm<SetMode, autopilot_interface_msgs::action::Takeoff>(
                    set_mode_client_, set_mode_request, goal_handle,
                    "Request mode", ArdupilotInterfaceState::VTOL_QLOITER_PRETAKEOFF);
            } else if ((current_fsm_state == ArdupilotInterfaceState::VTOL_QLOITER_PRETAKEOFF) && (current_time_us > (time_of_last_srv_req_us_ + sec_to_us(ACTION_REQ_DELAY_SEC)))) {
                auto arm_request = std::make_shared<CommandBool::Request>();
                arm_request->value = true;
                time_of_last_srv_req_us_ = current_time_us;
                call_service_and_update_fsm<CommandBool, autopilot_interface_msgs::action::Takeoff>(
                    arming_client_, arm_request, goal_handle,
                    "Request arm", ArdupilotInterfaceState::ARMED);
            } else if ((current_fsm_state == ArdupilotInterfaceState::ARMED) && (current_time_us > (time_of_last_srv_req_us_ + sec_to_us(ACTION_REQ_DELAY_SEC)))) {
                auto set_mode_request = std::make_shared<SetMode::Request>();
                set_mode_request->custom_mode = "GUIDED";
                time_of_last_srv_req_us_ = current_time_us;
                call_service_and_update_fsm<SetMode, autopilot_interface_msgs::action::Takeoff>(
                    set_mode_client_, set_mode_request, goal_handle,
                    "Request mode", ArdupilotInterfaceState::GUIDED_PRETAKEOFF);
            } else if ((current_fsm_state == ArdupilotInterfaceState::GUIDED_PRETAKEOFF) && (current_time_us > (time_of_last_srv_req_us_ + sec_to_us(ACTION_REQ_DELAY_SEC)))) {
                auto takeoff_request = std::make_shared<CommandTOL::Request>();
                takeoff_request->altitude = static_cast<float>(takeoff_altitude);
                time_of_last_srv_req_us_ = current_time_us;
                call_service_and_update_fsm<CommandTOL, autopilot_interface_msgs::action::Takeoff>(
                    takeoff_client_, takeoff_request, goal_handle,
                    "Request takeoff", ArdupilotInterfaceState::VTOL_TAKEOFF_MC);
            } else if ((current_fsm_state == ArdupilotInterfaceState::VTOL_TAKEOFF_MC) && (current_time_us > (time_of_last_srv_req_us_ + sec_to_us(ACTION_REQ_DELAY_SEC)))
                        && (std::abs(alt - (home_alt + takeoff_altitude)) < VTOL_TAKEOFF_ALT_THRESH)) {
                // This block is not implemented because heading is handled by ArduPilot's Q_WVANE_ENABLE
                time_of_last_srv_req_us_ = current_time_us;
                std::unique_lock<std::shared_mutex> lock(node_data_mutex_); // Use unique_lock for data writes
                aircraft_fsm_state_ = ArdupilotInterfaceState::VTOL_TAKEOFF_HEADING;
            } else if ((current_fsm_state == ArdupilotInterfaceState::VTOL_TAKEOFF_HEADING) && (current_time_us > (time_of_last_srv_req_us_ + sec_to_us(ACTION_REQ_DELAY_SEC)))) {
                auto set_mode_request = std::make_shared<SetMode::Request>();
                set_mode_request->custom_mode = "CRUISE";
                time_of_last_srv_req_us_ = current_time_us;
                call_service_and_update_fsm<SetMode, autopilot_interface_msgs::action::Takeoff>(
                    set_mode_client_, set_mode_request, goal_handle,
                    "Request mode", ArdupilotInterfaceState::VTOL_TAKEOFF_TRANSITION);
            // Long (e.g. 10sec) wait in CRUISE mode before sending the VTOL takeoff loiter mission
            } else if ((current_fsm_state == ArdupilotInterfaceState::VTOL_TAKEOFF_TRANSITION) && (current_time_us > (time_of_last_srv_req_us_ + sec_to_us(VTOL_TAKEOFF_TRANSITION_WAIT_SEC)))) {
                auto mission_request = std::make_shared<WaypointPush::Request>();
                mavros_msgs::msg::Waypoint wp1; // Create the first waypoint (dummy)
                wp1.frame = 3;
                wp1.command = 16; // NAV_WAYPOINT
                wp1.is_current = true;
                wp1.autocontinue = true;
                wp1.x_lat = 0.0;
                wp1.y_long = 0.0;
                wp1.z_alt = 0.0;
                mission_request->waypoints.push_back(wp1);
                mavros_msgs::msg::Waypoint wp2; // Create the second waypoint (loiter)
                auto [des_lat, des_lon] = lat_lon_from_cartesian(home_lat, home_lon, vtol_loiter_east, vtol_loiter_north);
                wp2.frame = 3;
                wp2.command = 17; // NAV_LOITER_UNLIM
                wp2.is_current = false;
                wp2.autocontinue = true;
                wp2.param3 = static_cast<float>(VTOL_TAKEOFF_LOITER_RADIUS);
                wp2.x_lat = des_lat;
                wp2.y_long = des_lon;
                wp2.z_alt = vtol_loiter_alt;
                mission_request->waypoints.push_back(wp2);
                time_of_last_srv_req_us_ = current_time_us;
                call_service_and_update_fsm<WaypointPush, autopilot_interface_msgs::action::Takeoff>(
                    wp_push_client_, mission_request, goal_handle,
                    "Request mission upload", ArdupilotInterfaceState::VTOL_TAKEOFF_MISSION_UPLOADED);
            } else if ((current_fsm_state == ArdupilotInterfaceState::VTOL_TAKEOFF_MISSION_UPLOADED) && (current_time_us > (time_of_last_srv_req_us_ + sec_to_us(ACTION_REQ_DELAY_SEC)))) {
                auto set_current_request = std::make_shared<WaypointSetCurrent::Request>();
                set_current_request->wp_seq = 1;
                time_of_last_srv_req_us_ = current_time_us;
                call_service_and_update_fsm<WaypointSetCurrent, autopilot_interface_msgs::action::Takeoff>(
                    set_wp_client_, set_current_request, goal_handle,
                    "Request to set current waypoint", ArdupilotInterfaceState::VTOL_TAKEOFF_MISSION_WP_SET);
            } else if ((current_fsm_state == ArdupilotInterfaceState::VTOL_TAKEOFF_MISSION_WP_SET) && (current_time_us > (time_of_last_srv_req_us_ + sec_to_us(ACTION_REQ_DELAY_SEC)))) {
                auto set_mode_request = std::make_shared<SetMode::Request>();
                set_mode_request->custom_mode = "AUTO";
                time_of_last_srv_req_us_ = current_time_us;
                call_service_and_update_fsm<SetMode, autopilot_interface_msgs::action::Takeoff>(
                    set_mode_client_, set_mode_request, goal_handle,
                    "Request mode", ArdupilotInterfaceState::VTOL_TAKEOFF_AUTO_MODE);
            } else if ((current_fsm_state == ArdupilotInterfaceState::VTOL_TAKEOFF_AUTO_MODE) && (current_time_us > (time_of_last_srv_req_us_ + sec_to_us(ACTION_REQ_DELAY_SEC)))) {
                auto command_request = std::make_shared<CommandLong::Request>();
                command_request->command = 300; // MAV_CMD_MISSION_START
                time_of_last_srv_req_us_ = current_time_us;
                call_service_and_update_fsm<CommandLong, autopilot_interface_msgs::action::Takeoff>(
                    command_long_client_, command_request, goal_handle,
                    "Request mission start", ArdupilotInterfaceState::FW_CRUISE);
            } else if ((current_fsm_state == ArdupilotInterfaceState::FW_CRUISE) && (current_time_us > (time_of_last_srv_req_us_ + sec_to_us(ACTION_REQ_DELAY_SEC)))) {
                feedback->message = "VTOL takeoff completed";
                goal_handle->publish_feedback(feedback);
                taking_off = false;
            }
        }
    }
    result->success = true;
    goal_handle->succeed(result);
    active_srv_or_act_flag_.store(false);
    return;
}

void ArdupilotInterface::abort_action()
{
    int mav_type = 0;
    {
        std::shared_lock<std::shared_mutex> lock(node_data_mutex_);
        mav_type = mav_type_;
    }
    // This is only sent once to be non-blocking but it could be implemented with a FSM to ensure the mode is changed
    auto set_mode_request = std::make_shared<SetMode::Request>();
    if (mav_type == 2) { // Multicopter
        set_mode_request->custom_mode = "BRAKE";
    } else if (mav_type == 1) { // Fixed-wing/VTOL
        set_mode_request->custom_mode = "LOITER";
    }
    set_mode_client_->async_send_request(set_mode_request,
        [this](rclcpp::Client<SetMode>::SharedFuture future) {
            if (future.get()->mode_sent) {
                RCLCPP_INFO(this->get_logger(), "Request mode success");
            } else {
                RCLCPP_WARN(this->get_logger(), "Request mode failed");
            }
        });

    std::unique_lock<std::shared_mutex> lock(node_data_mutex_); // Use unique_lock for data writes
    if (mav_type == 2) { // Multicopter
        aircraft_fsm_state_ = ArdupilotInterfaceState::MC_ORBIT; // MC_ORBIT, not MC_HOVER, so the next set_reposition request GUIDED before sending its setpoint
    } else if (mav_type == 1) { // Fixed-wing/VTOL
        aircraft_fsm_state_ = ArdupilotInterfaceState::FW_CRUISE;
    }
    active_srv_or_act_flag_.store(false);
}

std::pair<double, double> ArdupilotInterface::lat_lon_from_cartesian(double ref_lat, double ref_lon, double x_offset, double y_offset)
{
    double temp_lat = NAN, temp_lon = NAN;
    double bearing_ns = (y_offset >= 0) ? 0 : 180; // North-South offset (bearing 0 for north, 180 for south)
    geod.Direct(ref_lat, ref_lon, bearing_ns, std::abs(y_offset), temp_lat, temp_lon);
    double return_lat = NAN, return_lon = NAN;
    double bearing_ew = (x_offset >= 0) ? 90 : 270; // East-West offset (bearing 90 for east, 270 for west)
    geod.Direct(temp_lat, temp_lon, bearing_ew, std::abs(x_offset), return_lat, return_lon);
    return {return_lat, return_lon};
}

std::pair<double, double> ArdupilotInterface::lat_lon_from_polar(double ref_lat, double ref_lon, double dist, double bear)
{
    double return_lat = NAN, return_lon = NAN;
    geod.Direct(ref_lat, ref_lon, bear, dist, return_lat, return_lon);
    return {return_lat, return_lon};
}

std::string ArdupilotInterface::fsm_state_to_string(ArdupilotInterfaceState state)
{
    switch (state) {
        case ArdupilotInterfaceState::STARTED: return "STARTED";
        case ArdupilotInterfaceState::GUIDED_PRETAKEOFF: return "GUIDED_PRETAKEOFF";
        case ArdupilotInterfaceState::ARMED: return "ARMED";
        case ArdupilotInterfaceState::MC_HOVER: return "MC_HOVER";
        case ArdupilotInterfaceState::VTOL_QLOITER_PRETAKEOFF: return "VTOL_QLOITER_PRETAKEOFF";
        case ArdupilotInterfaceState::VTOL_TAKEOFF_MC: return "VTOL_TAKEOFF_MC";
        case ArdupilotInterfaceState::VTOL_TAKEOFF_HEADING: return "VTOL_TAKEOFF_HEADING";
        case ArdupilotInterfaceState::VTOL_TAKEOFF_TRANSITION: return "VTOL_TAKEOFF_TRANSITION";
        case ArdupilotInterfaceState::VTOL_TAKEOFF_MISSION_UPLOADED: return "VTOL_TAKEOFF_MISSION_UPLOADED";
        case ArdupilotInterfaceState::VTOL_TAKEOFF_MISSION_WP_SET: return "VTOL_TAKEOFF_MISSION_WP_SET";
        case ArdupilotInterfaceState::VTOL_TAKEOFF_AUTO_MODE: return "VTOL_TAKEOFF_AUTO_MODE";
        case ArdupilotInterfaceState::FW_CRUISE: return "FW_CRUISE";
        case ArdupilotInterfaceState::MC_ORBIT: return "MC_ORBIT";
        case ArdupilotInterfaceState::MC_ORBIT_RATE_PARAM_SET: return "MC_ORBIT_RATE_PARAM_SET";
        case ArdupilotInterfaceState::MC_ORBIT_MISSION_UPLOADED: return "MC_ORBIT_MISSION_UPLOADED";
        case ArdupilotInterfaceState::MC_ORBIT_MISSION_WP_SET: return "MC_ORBIT_MISSION_WP_SET";
        case ArdupilotInterfaceState::MC_ORBIT_AUTO_MODE: return "MC_ORBIT_AUTO_MODE";
        case ArdupilotInterfaceState::MC_ORBIT_TRANSFER: return "MC_ORBIT_TRANSFER";
        case ArdupilotInterfaceState::VTOL_ORBIT_MISSION_UPLOADED: return "VTOL_ORBIT_MISSION_UPLOADED";
        case ArdupilotInterfaceState::VTOL_ORBIT_MISSION_WP_SET: return "VTOL_ORBIT_MISSION_WP_SET";
        case ArdupilotInterfaceState::VTOL_ORBIT_AUTO_MODE: return "VTOL_ORBIT_AUTO_MODE";
        case ArdupilotInterfaceState::VTOL_ORBIT_MISSION_COMPLETED: return "VTOL_ORBIT_MISSION_COMPLETED";
        case ArdupilotInterfaceState::MC_RTL_PARAM_SET: return "MC_RTL_PARAM_SET";
        case ArdupilotInterfaceState::MC_RTL: return "MC_RTL";
        case ArdupilotInterfaceState::MC_RETURNED_READY_TO_LAND: return "MC_RETURNED_READY_TO_LAND";
        case ArdupilotInterfaceState::MC_LANDING: return "MC_LANDING";
        case ArdupilotInterfaceState::VTOL_LANDING_MISSION_UPLOADED: return "VTOL_LANDING_MISSION_UPLOADED";
        case ArdupilotInterfaceState::VTOL_LANDING_MISSION_WP_SET: return "VTOL_LANDING_MISSION_WP_SET";
        case ArdupilotInterfaceState::VTOL_LANDING_AUTO_MODE: return "VTOL_LANDING_AUTO_MODE";
        case ArdupilotInterfaceState::VTOL_LANDING_READY_FOR_QRTL: return "VTOL_LANDING_READY_FOR_QRTL";
        case ArdupilotInterfaceState::VTOL_QRTL_PARAM_SET: return "VTOL_QRTL_PARAM_SET";
        case ArdupilotInterfaceState::VTOL_QRTL: return "VTOL_QRTL";
        case ArdupilotInterfaceState::LANDED: return "LANDED";
        case ArdupilotInterfaceState::OFFBOARD: return "OFFBOARD";
        default: return "UNKNOWN";
    }
}

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::executors::MultiThreadedExecutor executor; // Or set num_threads with executor(rclcpp::ExecutorOptions(), 8);
    auto node = std::make_shared<ArdupilotInterface>();
    executor.add_node(node);
    executor.spin();
    rclcpp::shutdown();
    return 0;
}
