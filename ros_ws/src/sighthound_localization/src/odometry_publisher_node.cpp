/**
 * @file odometry_publisher_node.cpp
 * @brief Publishes the odom -> base chain and nav_msgs/Odometry from the configured source.
 */

#include "sighthound_localization/odometry_publisher_node.hpp"
#include "sighthound_localization/odom_math.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <format>
#include <initializer_list>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

#include "lifecycle_msgs/msg/state.hpp"

namespace sighthound_localization
{

namespace
{
// Only the newest sample matters, and a best-effort subscriber matches either publisher.
rclcpp::QoS baseStateQos()
{
    return rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();
}

// Rejects near-zero quaternions, which tf2 turns into NaN and drops silently, and normalises the
// rest so no scaled rotation reaches /tf.
std::optional<Quaternion> normalisedAttitude(const geometry_msgs::msg::Quaternion & q)
{
    const double norm2 = (q.w * q.w) + (q.x * q.x) + (q.y * q.y) + (q.z * q.z);
    if (!std::isfinite(norm2) || norm2 < kMinQuaternionNorm2)
    {
        return std::nullopt;
    }
    const double inv = 1.0 / std::sqrt(norm2);
    return Quaternion{q.x * inv, q.y * inv, q.z * inv, q.w * inv};
}

double wallNowS()
{
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch())
        .count();
}
}  // namespace

OdometryPublisher::OdometryPublisher(const rclcpp::NodeOptions & options)
    : rclcpp_lifecycle::LifecycleNode("odometry_publisher", options)
{
    declare_parameter<std::string>("odometry_source", "fast_lio");
    declare_parameter<std::string>("odom_frame_id", "odom");
    // REP-105 ground projection, the base frame Nav2 and slam_toolbox expect.
    declare_parameter<std::string>("base_frame_id", "base_footprint");
    // Empty means one edge carrying the full pose; naming a link splits it (see GroundSplit).
    declare_parameter<std::string>("body_frame_id", "base_link");
    declare_parameter<double>("max_tilt_deg", 80.0);
    // Empty means the LiDAR odometry already reports the frame this node publishes.
    declare_parameter<std::string>("lidar_body_frame_id", "imu_link");
    // fast_lio only: body height above the floor at the latch. FAST-LIO's origin knows no floor.
    declare_parameter<double>("start_height_m", 0.55);
    // Feet in TF give the body height above the floor on a walking robot, whatever the LiDAR
    // odometry's z drifts to; empty takes it from the odometry.
    declare_parameter<std::vector<std::string>>(
        "foot_frame_ids", std::vector<std::string>{"FL_foot", "FR_foot", "RL_foot", "RR_foot"});
    declare_parameter<double>("sole_below_foot_m", 0.032);
    // Per-sample slerp toward the IMU's tilt; must stay slow, see levelledAttitude().
    declare_parameter<double>("tilt_correction_gain", 0.05);
    declare_parameter<double>("publish_rate_hz", 50.0);
    declare_parameter<double>("source_timeout_ms", 500.0);
    declare_parameter<double>("wall_timeout_ms", 2000.0);
    declare_parameter<double>("max_speed_mps", 2.0);
    declare_parameter<double>("max_yaw_rate_rps", 4.0);
    declare_parameter<double>("pose_covariance", 1.0e-3);
    declare_parameter<double>("twist_covariance", 1.0e-2);
    declare_parameter<bool>("autostart", false);
}

bool OdometryPublisher::readParameters()
{
    const std::string source_name = get_parameter("odometry_source").as_string();
    const std::optional<OdometrySource> source = parseOdometrySource(source_name);
    if (!source)
    {
        RCLCPP_ERROR(
            get_logger(),
            "odometry_source='%s' is not a known source. Use 'fast_lio' (LiDAR-inertial), "
            "'sport_mode' (the B2's own leg odometry) or 'ground_truth' (exact simulator state, "
            "simulation only).",
            source_name.c_str());
        return false;
    }
    source_ = *source;

    start_height_m_ = get_parameter("start_height_m").as_double();
    tilt_correction_gain_ = get_parameter("tilt_correction_gain").as_double();
    odom_frame_id_ = get_parameter("odom_frame_id").as_string();
    base_frame_id_ = get_parameter("base_frame_id").as_string();
    body_frame_id_ = get_parameter("body_frame_id").as_string();
    lidar_body_frame_id_ = get_parameter("lidar_body_frame_id").as_string();
    foot_frame_ids_ = get_parameter("foot_frame_ids").as_string_array();
    sole_below_foot_m_ = get_parameter("sole_below_foot_m").as_double();
    if (!foot_frame_ids_.empty() && body_frame_id_.empty())
    {
        RCLCPP_ERROR(get_logger(), "foot_frame_ids needs body_frame_id: the height is the body's");
        return false;
    }
    max_tilt_rad_ = get_parameter("max_tilt_deg").as_double() * std::numbers::pi / 180.0;
    publish_rate_hz_ = get_parameter("publish_rate_hz").as_double();
    const double source_timeout_ms = get_parameter("source_timeout_ms").as_double();
    const double wall_timeout_ms = get_parameter("wall_timeout_ms").as_double();
    max_speed_mps_ = get_parameter("max_speed_mps").as_double();
    max_yaw_rate_rps_ = get_parameter("max_yaw_rate_rps").as_double();
    // A NaN or non-positive timeout would never go stale, which removes the stop that Nav2
    // relies on.
    const std::initializer_list<std::tuple<const char *, double, double, double>> ranges{
        {"start_height_m", start_height_m_, 0.0, 2.0},
        {"sole_below_foot_m", sole_below_foot_m_, 0.0, 0.2},
        {"publish_rate_hz", publish_rate_hz_, 1.0, 1000.0},
        {"source_timeout_ms", source_timeout_ms, 1.0, 600000.0},
        {"wall_timeout_ms", wall_timeout_ms, 1.0, 600000.0},
        {"max_speed_mps", max_speed_mps_, 0.01, 100.0},
        {"max_yaw_rate_rps", max_yaw_rate_rps_, 0.01, 100.0},
    };
    for (const auto & [name, value, lo, hi] : ranges)
    {
        if (const auto error = rangeError(name, value, lo, hi))
        {
            RCLCPP_ERROR(get_logger(), "%s", error->c_str());
            return false;
        }
    }
    watchdog_ = SourceWatchdog(source_timeout_ms / 1000.0, wall_timeout_ms / 1000.0);

    // Empty or self-referential frame ids reach tf2 as an error naming tf2, not this node.
    if (base_frame_id_.empty() || body_frame_id_ == base_frame_id_)
    {
        RCLCPP_ERROR(
            get_logger(),
            "base_frame_id ('%s') must be non-empty and different from body_frame_id ('%s'). "
            "Leave body_frame_id empty for a single transform.",
            base_frame_id_.c_str(),
            body_frame_id_.c_str());
        return false;
    }
    if (max_tilt_rad_ <= 0.0 || max_tilt_rad_ >= std::numbers::pi)
    {
        RCLCPP_ERROR(
            get_logger(),
            "max_tilt_deg must be in (0, 180), got %f",
            get_parameter("max_tilt_deg").as_double());
        return false;
    }
    // 1.0 would substitute the IMU's tilt outright (see levelledAttitude()); 0.0 disables.
    if (tilt_correction_gain_ < 0.0 || tilt_correction_gain_ >= 1.0)
    {
        RCLCPP_ERROR(
            get_logger(), "tilt_correction_gain must be in [0, 1), got %f", tilt_correction_gain_);
        return false;
    }

    pose_covariance_ = diagonalCovariance(get_parameter("pose_covariance").as_double());
    twist_covariance_ = diagonalCovariance(get_parameter("twist_covariance").as_double());
    return true;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
OdometryPublisher::on_configure(const rclcpp_lifecycle::State & /*state*/)
{
    // Nothing is created before the parameters pass: a refused source leaves no /tf publisher.
    if (!readParameters())
    {
        return CallbackReturn::FAILURE;
    }

    tf_broadcaster_.emplace(*this);
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("~/odom", rclcpp::QoS(10));
    if (source_ == OdometrySource::kGroundTruth || source_ == OdometrySource::kSportMode)
    {
        base_state_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            "~/base_state",
            baseStateQos(),
            [this](const nav_msgs::msg::Odometry::ConstSharedPtr & msg) { onBaseState(msg); });
    }
    else
    {
        lidar_odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            "~/lidar_odometry",
            baseStateQos(),
            [this](const nav_msgs::msg::Odometry::ConstSharedPtr & msg) { onLidarOdometry(msg); });
        // The trunk IMU, since the trunk attitude is what gets levelled: at the latch, then
        // continuously against FAST-LIO's tilt drift.
        imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
            "~/imu", baseStateQos(), [this](const sensor_msgs::msg::Imu::ConstSharedPtr & msg) {
                onImu(msg);
            });
    }
    // TF for the LiDAR's body frame (fast_lio) and for the feet (any source).
    if (!lidar_body_frame_id_.empty() || !foot_frame_ids_.empty())
    {
        tf_buffer_.emplace(get_clock());
        tf_listener_.emplace(*tf_buffer_, this, false);
    }

    source_topic_ =
        base_state_sub_ ? base_state_sub_->get_topic_name() : lidar_odom_sub_->get_topic_name();
    const std::string chain =
        body_frame_id_.empty()
            ? std::format("{} -> {}", odom_frame_id_, base_frame_id_)
            : std::format("{} -> {} -> {}", odom_frame_id_, base_frame_id_, body_frame_id_);
    if (source_ == OdometrySource::kGroundTruth)
    {
        RCLCPP_INFO(
            get_logger(),
            "Configured on sim ground truth: %s from %s. This is the simulator's exact state, "
            "not an estimate; it has no drift, noise or latency.",
            chain.c_str(),
            source_topic_.c_str());
    }
    else if (source_ == OdometrySource::kSportMode)
    {
        RCLCPP_INFO(
            get_logger(),
            "Configured on the B2's sport-mode odometry: %s from %s. Leg odometry drifts, more "
            "than LiDAR-inertial; map -> odom corrects it.",
            chain.c_str(),
            source_topic_.c_str());
    }
    else
    {
        RCLCPP_INFO(
            get_logger(),
            "Configured on LiDAR-inertial odometry: %s from %s. Unlike the sim source this is "
            "an estimate and it drifts; correcting it is what map -> odom is for.",
            chain.c_str(),
            source_topic_.c_str());
    }
    return CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
OdometryPublisher::on_cleanup(const rclcpp_lifecycle::State & /*state*/)
{
    releaseResources();
    have_sample_ = false;
    watchdog_.reset();
    have_orientation_ = false;
    have_imu_orientation_ = false;
    // Not gated by have_* flags, so a re-configure would publish the last session's values.
    tilt_correction_ = Quaternion{};
    world_twist_ = PlanarTwist{};
    // A re-configure starts a new odom frame.
    lidar_origin_latched_ = false;
    return CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
OdometryPublisher::on_activate(const rclcpp_lifecycle::State & previous_state)
{
    // The base class activates odom_pub_; if that fails, the timer must not start.
    const auto base_result = LifecycleNode::on_activate(previous_state);
    if (base_result != CallbackReturn::SUCCESS)
    {
        return base_result;
    }
    const auto period = std::chrono::duration<double>(1.0 / publish_rate_hz_);
    timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period), [this] { onTimer(); });
    return CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
OdometryPublisher::on_deactivate(const rclcpp_lifecycle::State & previous_state)
{
    timer_.reset();
    return LifecycleNode::on_deactivate(previous_state);
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
OdometryPublisher::on_shutdown(const rclcpp_lifecycle::State & /*state*/)
{
    releaseResources();
    return CallbackReturn::SUCCESS;
}

void OdometryPublisher::releaseResources()
{
    timer_.reset();
    base_state_sub_.reset();
    imu_sub_.reset();
    lidar_odom_sub_.reset();
    odom_pub_.reset();
    tf_broadcaster_.reset();
    tf_listener_.reset();
    tf_buffer_.reset();
}

bool OdometryPublisher::bringUp()
{
    if (!get_parameter("autostart").as_bool())
    {
        return true;
    }
    // Brought up here, not by launch events: a state change reported before launch has matched
    // the node's event topic is lost.
    return configure().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE
           && activate().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
}

std::optional<double> OdometryPublisher::heightFromFeetInTf(const Quaternion & tilt)
{
    if (foot_frame_ids_.empty() || !tf_buffer_)
    {
        return std::nullopt;
    }
    const tf2_ros::Buffer & buffer = *tf_buffer_;
    std::vector<Pose3d> feet;
    feet.reserve(foot_frame_ids_.size());
    try
    {
        for (const std::string & foot : foot_frame_ids_)
        {
            // The newest leg state: the height is wanted now, not at a scan's start.
            const auto tf = buffer.lookupTransform(body_frame_id_, foot, tf2::TimePointZero);
            feet.push_back(Pose3d{
                .x = tf.transform.translation.x,
                .y = tf.transform.translation.y,
                .z = tf.transform.translation.z,
                .q = Quaternion{
                    tf.transform.rotation.x,
                    tf.transform.rotation.y,
                    tf.transform.rotation.z,
                    tf.transform.rotation.w}});
        }
    }
    catch (const tf2::TransformException & e)
    {
        RCLCPP_WARN_THROTTLE(
            get_logger(),
            steady_clock_,
            5000,
            "No feet in TF (%s): the body height follows the LiDAR odometry.",
            e.what());
        return std::nullopt;
    }
    return heightFromFeet(feet, tilt, sole_below_foot_m_);
}

bool OdometryPublisher::lookUpLidarBodyOffset()
{
    if (lidar_body_frame_id_.empty())
    {
        return true;  // identity, already the default
    }
    if (!tf_buffer_)
    {
        return false;  // not configured yet
    }
    const tf2_ros::Buffer & buffer = *tf_buffer_;
    const std::string & body = body_frame_id_.empty() ? base_frame_id_ : body_frame_id_;
    try
    {
        // Not cached, so a corrected mount is followed. TimePointZero pairs the newest state
        // with a scan up to one FAST-LIO period older.
        const auto tf = buffer.lookupTransform(lidar_body_frame_id_, body, tf2::TimePointZero);
        lio_body_from_base_.x = tf.transform.translation.x;
        lio_body_from_base_.y = tf.transform.translation.y;
        lio_body_from_base_.z = tf.transform.translation.z;
        lio_body_from_base_.q = Quaternion{
            tf.transform.rotation.x,
            tf.transform.rotation.y,
            tf.transform.rotation.z,
            tf.transform.rotation.w};
        return true;
    }
    catch (const tf2::TransformException & e)
    {
        RCLCPP_WARN_THROTTLE(
            get_logger(),
            steady_clock_,
            5000,
            "Waiting for %s -> %s: %s",
            lidar_body_frame_id_.c_str(),
            body.c_str(),
            e.what());
        return false;
    }
}

bool OdometryPublisher::latchLidarOrigin(const Pose3d & lio_from_base)
{
    if (!have_imu_orientation_)
    {
        RCLCPP_WARN_THROTTLE(
            get_logger(),
            steady_clock_,
            5000,
            "Have LiDAR odometry but no IMU attitude yet; cannot level the odom frame.");
        return false;
    }

    // The latch is permanent, so refuse it while the robot is falling.
    const double tilt = tiltFromVertical(imu_orientation_);
    if (tilt > max_tilt_rad_)
    {
        RCLCPP_WARN_THROTTLE(
            get_logger(),
            steady_clock_,
            2000,
            "Not latching the odom origin at %.1f degrees from vertical (limit %.1f); waiting "
            "for the robot to be upright.",
            tilt * 180.0 / std::numbers::pi,
            max_tilt_rad_ * 180.0 / std::numbers::pi);
        return false;
    }

    // The origin, facing +x, at start_height_m, with the IMU's tilt: only the heading is dropped.
    Pose3d start;
    start.z = start_height_m_;
    start.q =
        splitGroundProjection(0.0, 0.0, 0.0, imu_orientation_, quaternionToYaw(imu_orientation_))
            .tilt;

    odom_from_lio_ = composePose(start, invertPose(lio_from_base));
    lidar_origin_latched_ = true;
    RCLCPP_INFO(
        get_logger(),
        "Latched the odom origin against the IMU attitude; %s starts at (0, 0, %.3f).",
        (body_frame_id_.empty() ? base_frame_id_ : body_frame_id_).c_str(),
        start_height_m_);
    return true;
}

void OdometryPublisher::onLidarOdometry(const nav_msgs::msg::Odometry::ConstSharedPtr & msg)
{
    if (!lookUpLidarBodyOffset())
    {
        return;
    }

    // Normalised: everything downstream inverts by conjugate, which assumes a unit quaternion.
    const std::optional<Quaternion> lidar_attitude = normalisedAttitude(msg->pose.pose.orientation);

    Pose3d lio_from_lidar_body;
    lio_from_lidar_body.x = msg->pose.pose.position.x;
    lio_from_lidar_body.y = msg->pose.pose.position.y;
    lio_from_lidar_body.z = msg->pose.pose.position.z;
    lio_from_lidar_body.q = lidar_attitude.value_or(Quaternion{});

    // A diverged scan match reports NaN; reject it before it can reach the permanent latch.
    if (!lidar_attitude.has_value() || !isUsablePose(lio_from_lidar_body))
    {
        RCLCPP_WARN_THROTTLE(
            get_logger(),
            steady_clock_,
            5000,
            "Discarding an unusable LiDAR odometry sample (non-finite position, or a "
            "quaternion too close to zero to normalise).");
        return;
    }

    const Pose3d lio_from_base = composePose(lio_from_lidar_body, lio_body_from_base_);
    if (!lidar_origin_latched_ && !latchLidarOrigin(lio_from_base))
    {
        return;
    }
    const Pose3d base_in_odom = composePose(odom_from_lio_, lio_from_base);

    // FAST-LIO's own stamp, which is the scan time rather than the time its solver finished.
    const rclcpp::Time stamp(msg->header.stamp, get_clock()->get_clock_type());
    const PlanarPose previous = pose_;
    const bool have_previous = have_sample_;
    const double dt = have_previous ? (stamp - last_sample_stamp_).seconds() : 0.0;
    // The same sample again: nothing new to difference, and no interval to judge a move over.
    if (have_previous && dt == 0.0)
    {
        return;
    }

    // A diverged match jumps the pose: drop a sample no gait could reach. It does not become the
    // reference, and if such samples persist the source timeout stops publishing odom.
    if (have_previous)
    {
        const PlanarPose next{base_in_odom.x, base_in_odom.y, quaternionToYaw(base_in_odom.q)};
        const ImpliedRates rates = impliedRates(previous, next, dt);
        if (isJump(rates, max_speed_mps_, max_yaw_rate_rps_))
        {
            RCLCPP_WARN_THROTTLE(
                get_logger(),
                steady_clock_,
                2000,
                "Discarding a LiDAR odometry jump: %.2f m/s, %.2f rad/s since the last sample "
                "(limits %.2f m/s, %.2f rad/s)",
                rates.speed_mps,
                rates.yaw_rate_rps,
                max_speed_mps_,
                max_yaw_rate_rps_);
            return;
        }
    }

    pose_.x = base_in_odom.x;
    pose_.y = base_in_odom.y;
    pose_z_ = base_in_odom.z;

    applyOrientation(levelledAttitude(base_in_odom.q));

    // FAST-LIO leaves twist empty and Nav2's controller reads it, so difference the poses.
    // Below the dt floor a near-duplicate stamp would make tens of m/s; keep the last twist.
    if (dt >= kMinTwistDtS)
    {
        world_twist_ = PlanarTwist{
            (pose_.x - previous.x) / dt,
            (pose_.y - previous.y) / dt,
            wrapAngle(pose_.yaw - previous.yaw) / dt};
    }
    noteSample(stamp);
}

Quaternion OdometryPublisher::levelledAttitude(const Quaternion & lidar_attitude)
{
    if (!have_imu_orientation_)
    {
        return lidar_attitude;
    }

    // Removes FAST-LIO's slow gravity drift, which lifts distant floor over the costmap's cut.
    // Only the slow part: the IMU sample can be a scan period newer than this pose, mid-step.
    const double lidar_yaw = quaternionToYaw(lidar_attitude);
    const Quaternion lidar_tilt =
        splitGroundProjection(0.0, 0.0, 0.0, lidar_attitude, lidar_yaw).tilt;
    const Quaternion imu_tilt =
        splitGroundProjection(0.0, 0.0, 0.0, imu_orientation_, quaternionToYaw(imu_orientation_))
            .tilt;

    const Quaternion error = composeRotation(imu_tilt, invertRotation(lidar_tilt));
    tilt_correction_ = slerp(tilt_correction_, error, tilt_correction_gain_);
    return composeAttitude(lidar_yaw, composeRotation(tilt_correction_, lidar_tilt));
}

void OdometryPublisher::applyOrientation(const Quaternion & q)
{
    orientation_ = q;

    // Past max tilt, yaw is ill-conditioned, so hold the heading; the attitude still goes out.
    // The first sample always sets it.
    if (tiltFromVertical(q) <= max_tilt_rad_ || !have_orientation_)
    {
        pose_.yaw = quaternionToYaw(q);
    }
    else
    {
        RCLCPP_WARN_THROTTLE(
            get_logger(),
            steady_clock_,
            2000,
            "Tilted %.1f degrees from vertical (limit %.1f); holding the last heading. The robot "
            "is falling, not turning.",
            tiltFromVertical(q) * 180.0 / std::numbers::pi,
            max_tilt_rad_ * 180.0 / std::numbers::pi);
    }
    have_orientation_ = true;
}

void OdometryPublisher::onBaseState(const nav_msgs::msg::Odometry::ConstSharedPtr & msg)
{
    // A full base pose and body-frame twist: the simulator's truth or the sport-mode odometry.
    const auto & p = msg->pose.pose.position;
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
    {
        // A diverged source publishes NaN, which tf2 would drop silently.
        RCLCPP_WARN_THROTTLE(
            get_logger(), steady_clock_, 5000, "Discarding a non-finite position sample.");
        return;
    }

    const std::optional<Quaternion> attitude = normalisedAttitude(msg->pose.pose.orientation);
    if (!attitude)
    {
        RCLCPP_WARN_THROTTLE(
            get_logger(),
            steady_clock_,
            5000,
            "Base-state quaternion is unusable; not publishing an orientation.");
        return;
    }

    pose_.x = p.x;
    pose_.y = p.y;
    pose_z_ = p.z;
    applyOrientation(*attitude);

    // The wire twist is body-frame; world_twist_ is odom-frame and rotated back on publish.
    const auto & v = msg->twist.twist.linear;
    const double c = std::cos(pose_.yaw);
    const double s = std::sin(pose_.yaw);
    world_twist_ =
        PlanarTwist{(v.x * c) - (v.y * s), (v.x * s) + (v.y * c), msg->twist.twist.angular.z};

    noteSample(rclcpp::Time(msg->header.stamp, get_clock()->get_clock_type()));
}

void OdometryPublisher::onImu(const sensor_msgs::msg::Imu::ConstSharedPtr & msg)
{
    // The trunk IMU, which the adapter publishes from LowState on both tracks. Gravity reference
    // only; heading comes from the scan match.
    const std::optional<Quaternion> attitude = normalisedAttitude(msg->orientation);
    if (!attitude)
    {
        RCLCPP_WARN_THROTTLE(
            get_logger(),
            steady_clock_,
            5000,
            "IMU quaternion is unusable; not levelling against it.");
        return;
    }
    imu_orientation_ = *attitude;
    have_imu_orientation_ = true;
}

void OdometryPublisher::noteSample(const rclcpp::Time & stamp)
{
    // The watchdog tracks the last stamp change, not the last message: a wedged source can repeat
    // a sample.
    watchdog_.onSample(stamp.nanoseconds(), now().seconds(), wallNowS());
    last_sample_stamp_ = stamp;
    have_sample_ = true;
}

void OdometryPublisher::onTimer()
{
    if (!have_orientation_)
    {
        RCLCPP_WARN_THROTTLE(
            get_logger(), steady_clock_, 5000, "Waiting for a usable orientation.");
        return;
    }
    if (!have_sample_)
    {
        RCLCPP_WARN_THROTTLE(
            get_logger(),
            steady_clock_,
            5000,
            "No base state received yet on %s; publishing nothing.",
            source_topic_.c_str());
        return;
    }

    // Each budget on its own clock, from the moment the stamp last changed: the stamp itself is
    // never compared with now(), and the simulator can run below real time.
    const double ros_s = now().seconds();
    const double wall_s = wallNowS();
    if (watchdog_.stale(ros_s, wall_s))
    {
        // Go silent rather than re-stamp: a frozen pose with fresh stamps looks like a robot
        // standing still.
        RCLCPP_WARN_THROTTLE(
            get_logger(),
            steady_clock_,
            2000,
            "Base state stamp has not advanced for %.3f s of ROS time, %.3f s of wall time; "
            "stopped publishing %s -> %s.",
            watchdog_.rosElapsed(ros_s),
            watchdog_.wallElapsed(wall_s),
            odom_frame_id_.c_str(),
            base_frame_id_.c_str());
        return;
    }
    // Both edges and /odom carry the source's stamp: a repeat would give tf2 a second value for
    // the same time.
    if (!watchdog_.hasNewStamp())
    {
        return;
    }
    watchdog_.markPublished();

    const Quaternion orientation = orientation_;
    const PlanarTwist body_twist = toBodyTwist(world_twist_, pose_.yaw);
    const rclcpp::Time stamp = last_sample_stamp_;

    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = stamp;
    tf.header.frame_id = odom_frame_id_;
    tf.child_frame_id = base_frame_id_;

    if (body_frame_id_.empty())
    {
        tf.transform.translation.x = pose_.x;
        tf.transform.translation.y = pose_.y;
        tf.transform.translation.z = pose_z_;
        tf.transform.rotation.x = orientation.x;
        tf.transform.rotation.y = orientation.y;
        tf.transform.rotation.z = orientation.z;
        tf.transform.rotation.w = orientation.w;
        if (tf_broadcaster_)
        {
            tf_broadcaster_->sendTransform(tf);
        }
    }
    else
    {
        GroundSplit split =
            splitGroundProjection(pose_.x, pose_.y, pose_z_, orientation, pose_.yaw);
        if (const std::optional<double> height = heightFromFeetInTf(split.tilt))
        {
            split.child_z = *height;
        }
        const Quaternion heading = yawToQuaternion(split.footprint.yaw);

        tf.transform.translation.x = split.footprint.x;
        tf.transform.translation.y = split.footprint.y;
        tf.transform.translation.z = 0.0;
        tf.transform.rotation.x = heading.x;
        tf.transform.rotation.y = heading.y;
        tf.transform.rotation.z = heading.z;
        tf.transform.rotation.w = heading.w;

        geometry_msgs::msg::TransformStamped body_tf;
        body_tf.header.stamp = stamp;
        body_tf.header.frame_id = base_frame_id_;
        body_tf.child_frame_id = body_frame_id_;
        body_tf.transform.translation.z = split.child_z;
        body_tf.transform.rotation.x = split.tilt.x;
        body_tf.transform.rotation.y = split.tilt.y;
        body_tf.transform.rotation.z = split.tilt.z;
        body_tf.transform.rotation.w = split.tilt.w;

        // One call: both edges share a stamp, and no consumer should see the chain half-updated.
        if (tf_broadcaster_)
        {
            tf_broadcaster_->sendTransform({tf, body_tf});
        }
    }

    if (!odom_pub_ || !odom_pub_->is_activated())
    {
        return;
    }

    // Nav2's costmap and controller server read velocity from Odometry, not from TF.
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = odom_frame_id_;
    odom.child_frame_id = base_frame_id_;
    // Copied from the transform above so the two cannot disagree; with a split chain that is the
    // footprint, which child_frame_id names.
    odom.pose.pose.position.x = tf.transform.translation.x;
    odom.pose.pose.position.y = tf.transform.translation.y;
    odom.pose.pose.position.z = tf.transform.translation.z;
    odom.pose.pose.orientation = tf.transform.rotation;
    odom.twist.twist.linear.x = body_twist.vx;
    odom.twist.twist.linear.y = body_twist.vy;
    odom.twist.twist.angular.z = body_twist.omega;
    std::copy(pose_covariance_.begin(), pose_covariance_.end(), odom.pose.covariance.begin());
    std::copy(twist_covariance_.begin(), twist_covariance_.end(), odom.twist.covariance.begin());
    odom_pub_->publish(odom);
}

}  // namespace sighthound_localization
