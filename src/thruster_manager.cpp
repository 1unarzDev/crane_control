#include <crane_control/thruster_manager.hpp>

#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <stdexcept>

#include <rclcpp_components/register_node_macro.hpp>

namespace crane_control
{

ThrusterManager::ThrusterManager(const rclcpp::NodeOptions & options)
: Node("thruster_manager", options)
{
    RCLCPP_INFO(this->get_logger(), "Starting thruster manager node...");

    // ---------------------------
    // Declare parameters
    // ---------------------------
    this->declare_parameter<std::string>("robot_description", "");
    this->declare_parameter<std::string>("thruster_map", "");

    // ---------------------------
    // Read parameters safely
    // ---------------------------
    std::string urdf_param;
    this->get_parameter_or("robot_description", urdf_param, std::string(""));
    if (urdf_param.empty()) {
        RCLCPP_ERROR(this->get_logger(), "robot_description parameter is empty");
        throw std::runtime_error("robot_description parameter is empty");
    }

    std::string yaml_path;
    this->get_parameter_or("thruster_map", yaml_path, std::string(""));
    if (yaml_path.empty()) {
        RCLCPP_ERROR(this->get_logger(), "thruster_map parameter is empty");
        throw std::runtime_error("thruster_map parameter not set");
    }

    // ---------------------------
    // Load URDF safely
    // ---------------------------
    if (!model_.loadURDF(urdf_param)) {
        RCLCPP_ERROR(this->get_logger(), "Failed to load URDF");
        throw std::runtime_error("Failed to load URDF");
    }

    allocator_.setThrusters(model_.getThrusters());

    // ---------------------------
    // Initialize state explicitly
    // ---------------------------
    if (mode_ == AllocationMode::TWIST_2D)
        current_velocity_ = Eigen::VectorXd::Zero(3);
    else
        current_velocity_ = Eigen::VectorXd::Zero(6);

    rc_configs_.resize(model_.getThrusters().size());
    for (size_t i = 0; i < rc_configs_.size(); ++i) {
      rc_configs_[i].channel = i + 1;   // or from YAML
      rc_configs_[i].neutral_pwm = 1500;
    }

    // ---------------------------
    // Load thruster maps
    // ---------------------------
    loadThrustPWMMaps(yaml_path);

    // ---------------------------
    // ROS interfaces
    // ---------------------------
    cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", 10,
        std::bind(&ThrusterManager::cmdVelCallback, this, std::placeholders::_1)
    );

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/odom", 10,
        std::bind(&ThrusterManager::odomCallback, this, std::placeholders::_1)
    );

    // ---------------------------
    // MAVROS node setup
    // ---------------------------
    rclcpp::NodeOptions mav_options;
    mav_options.arguments({"--ros-args", "-r", "__node:=thruster_manager_mavros"});
    mavros_node_ = rclcpp::Node::make_shared("_", mav_options);

    auto pub = mavros_node_->create_publisher<mavros_msgs::msg::OverrideRCIn>(
        "mavros/rc/override", rclcpp::SystemDefaultsQoS());

    rt_override_rc_pub_ =
      std::make_unique<realtime_tools::RealtimePublisher<mavros_msgs::msg::OverrideRCIn>>(pub);

    rt_override_rc_pub_->lock();
    for (auto & ch : rt_override_rc_pub_->msg_.channels)
        ch = mavros_msgs::msg::OverrideRCIn::CHAN_NOCHANGE;
    rt_override_rc_pub_->unlock();

    set_params_client_ =
      mavros_node_->create_client<rcl_interfaces::srv::SetParameters>(
        "mavros/param/set_parameters");

    // Wait for MAVROS
    using namespace std::chrono_literals;
    while (!set_params_client_->wait_for_service(1s)) {
        if (!rclcpp::ok())
            throw std::runtime_error("MAVROS param service unavailable");
    }

    enablePassthrough();

    RCLCPP_INFO(this->get_logger(), "Thruster manager initialized successfully");
}

ThrusterManager::~ThrusterManager()
{
  stopThrusters();
}

void ThrusterManager::enablePassthrough()
{
  std::vector<rcl_interfaces::msg::Parameter> params;

  for (size_t i = 0; i < rc_configs_.size(); ++i) {
    rcl_interfaces::msg::Parameter p;
    p.name = "SERVO" + std::to_string(rc_configs_[i].channel) + "_FUNCTION";
    p.value.type = rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER;
    p.value.integer_value = 1; // RC passthrough
    params.push_back(p);
  }

  auto req = std::make_shared<rcl_interfaces::srv::SetParameters::Request>();
  req->parameters = params;

  for (int i = 0; i < max_retries_; ++i) {
    auto future = set_params_client_->async_send_request(req);
    if (rclcpp::spin_until_future_complete(mavros_node_, future) ==
        rclcpp::FutureReturnCode::SUCCESS)
    {
      rc_active_ = true;
      stopThrusters();
      return;
    }
  }

  throw std::runtime_error("Failed to enable RC passthrough");
}

void ThrusterManager::stopThrusters()
{
  if (!rt_override_rc_pub_ || !rt_override_rc_pub_->trylock())
    return;

  for (const auto & cfg : rc_configs_)
    rt_override_rc_pub_->msg_.channels[cfg.channel - 1] = cfg.neutral_pwm;

  rt_override_rc_pub_->unlockAndPublish();
}

void ThrusterManager::loadThrustPWMMaps(std::string yaml_path)
{
    if (yaml_path.empty())
        throw std::runtime_error("thruster_map parameter not set");

    YAML::Node config;
    try {
        config = YAML::LoadFile(yaml_path);
    } catch (const YAML::Exception& e) {
        throw std::runtime_error(
            std::string("Failed to load thruster_map YAML: ") + e.what());
    }

    const auto& thrusters = model_.getThrusters();

    thrust_to_pwm_.resize(thrusters.size());
    min_thrust_.resize(thrusters.size());
    max_thrust_.resize(thrusters.size());

    for (size_t i = 0; i < thrusters.size(); ++i)
    {
        const std::string& link_name = thrusters[i].link_name;

        if (!config[link_name])
            throw std::runtime_error("PWM map missing thruster: " + link_name);

        std::vector<std::pair<double, uint16_t>> map;

        for (const auto& node : config[link_name])
        {
            double thrust = node[0].as<double>();
            uint16_t pwm = node[1].as<uint16_t>();
            map.emplace_back(thrust, pwm);
        }

        if (map.empty())
            throw std::runtime_error("Empty PWM map for thruster: " + link_name);

        std::sort(map.begin(), map.end(),
                  [](const auto& a, const auto& b) {
                      return a.first < b.first;
                  });

        thrust_to_pwm_[i] = map;
        min_thrust_[i] = map.front().first;
        max_thrust_[i] = map.back().first;
    }
}

void ThrusterManager::odomCallback(
    const nav_msgs::msg::Odometry::SharedPtr msg)
{
    if (mode_ == AllocationMode::TWIST_2D)
    {
        current_velocity_ << msg->twist.twist.linear.x,
                             msg->twist.twist.linear.y,
                             msg->twist.twist.angular.z;
    }
    else
    {
        current_velocity_.resize(6);
        current_velocity_ << msg->twist.twist.linear.x,
                             msg->twist.twist.linear.y,
                             msg->twist.twist.linear.z,
                             msg->twist.twist.angular.x,
                             msg->twist.twist.angular.y,
                             msg->twist.twist.angular.z;
    }
}

void ThrusterManager::cmdVelCallback(
    const geometry_msgs::msg::Twist::SharedPtr msg)
{
    // Safety: require valid odometry state
    if (current_velocity_.size() == 0)
        return;

    Eigen::VectorXd v_des;
    if (mode_ == AllocationMode::TWIST_2D)
    {
        v_des.resize(3);
        v_des << msg->linear.x,
                 msg->linear.y,
                 msg->angular.z;
    }
    else
    {
        v_des.resize(6);
        v_des << msg->linear.x,
                 msg->linear.y,
                 msg->linear.z,
                 msg->angular.x,
                 msg->angular.y,
                 msg->angular.z;
    }

    // ---------------------------
    // Compute desired wrench
    // ---------------------------
    Eigen::VectorXd desired_wrench;
    if (mode_ == AllocationMode::TWIST_2D)
        desired_wrench = model_.wrenchFromTwist2D(v_des, current_velocity_);
    else
        desired_wrench = model_.wrenchFromTwist3D(v_des, current_velocity_);

    // Sanity check
    if (desired_wrench.size() == 0)
        throw std::runtime_error("Computed empty desired wrench");

    // ---------------------------
    // Allocate thruster forces
    // ---------------------------
    auto thrusts = allocator_.allocate(
        desired_wrench,
        mode_,
        min_thrust_,
        max_thrust_
    );

    // ---------------------------
    // Map to PWM
    // ---------------------------
    if (!rc_active_)
      return;

    if (rt_override_rc_pub_->trylock()) {
        for (size_t i = 0; i < thrusts.size(); ++i) {
            const int idx = rc_configs_[i].channel - 1;
            if (idx >= 0 && static_cast<size_t>(idx) < rt_override_rc_pub_->msg_.channels.size()) {
                rt_override_rc_pub_->msg_.channels[idx] =
                    thrustToPWM(i, thrusts[i]);
            }
        }
        rt_override_rc_pub_->unlockAndPublish();
    }
}

uint16_t ThrusterManager::thrustToPWM(
    size_t thruster_idx,
    double thrust)
{
    const auto& map = thrust_to_pwm_[thruster_idx];

    if (thrust <= map.front().first)
        return map.front().second;

    if (thrust >= map.back().first)
        return map.back().second;

    for (size_t j = 1; j < map.size(); ++j)
    {
        if (thrust < map[j].first)
        {
            double t0 = map[j - 1].first;
            double t1 = map[j].first;
            uint16_t p0 = map[j - 1].second;
            uint16_t p1 = map[j].second;

            return static_cast<uint16_t>(
                p0 + (thrust - t0) * (p1 - p0) / (t1 - t0)
            );
        }
    }

    return map.back().second;
}

} // namespace crane_control

RCLCPP_COMPONENTS_REGISTER_NODE(crane_control::ThrusterManager)
