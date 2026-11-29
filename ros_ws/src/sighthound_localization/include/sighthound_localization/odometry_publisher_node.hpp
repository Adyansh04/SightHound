#ifndef SIGHTHOUND_LOCALIZATION_ODOMETRY_PUBLISHER_NODE_HPP
#define SIGHTHOUND_LOCALIZATION_ODOMETRY_PUBLISHER_NODE_HPP

/**
 * @file odometry_publisher_node.hpp
 * @brief LifecycleNode publishing the odom -> base chain, from a source it names explicitly.
 */

#include <array>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sighthound_localization/odom_math.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"

namespace sighthound_localization
{

/**
 * @brief Publishes the odom -> base chain and nav_msgs/Odometry from the configured source.
 *
 * Lifecycle so a refused configuration is observable: on_configure fails and leaves no
 * publisher or broadcaster behind.
 */
class OdometryPublisher : public rclcpp_lifecycle::LifecycleNode
{
public:
    using CallbackReturn =
        rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

    explicit OdometryPublisher(const rclcpp::NodeOptions & options);

    CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
    CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
    CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
    CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
    CallbackReturn on_shutdown(const rclcpp_lifecycle::State & previous_state) override;

    /**
     * @brief Configures and activates the node when `autostart` is set.
     * @return False when it is set and the node did not reach the active state; true when it is
     *         not set (a lifecycle manager brings the node up) or the node is active.
     */
    [[nodiscard]] bool bringUp();

private:
    /**
     * @brief Reads and validates every parameter.
     *
     * @return False when configure must fail.
     */
    bool readParameters();

    /**
     * @brief Takes a full base state: the simulator's truth, or the B2's sport-mode odometry.
     */
    void onBaseState(const nav_msgs::msg::Odometry::ConstSharedPtr & msg);

    /**
     * @brief Takes the trunk IMU's attitude, the fast_lio source's gravity reference.
     */
    void onImu(const sensor_msgs::msg::Imu::ConstSharedPtr & msg);

    /**
     * @brief Takes a FAST-LIO pose, levels it, and differences it for the twist.
     */
    void onLidarOdometry(const nav_msgs::msg::Odometry::ConstSharedPtr & msg);

    /**
     * @brief Latches odom_from_lio_ so the first LiDAR sample lands at a canonical start pose.
     *
     * @param lio_from_base The first pose the LiDAR odometry reported.
     * @return False, leaving the origin unlatched, until an upright IMU attitude has arrived.
     */
    bool latchLidarOrigin(const Pose3d & lio_from_base);

    /**
     * @brief Stores an orientation and re-derives the heading, held past max_tilt_rad_.
     */
    void applyOrientation(const Quaternion & q);

    /**
     * @brief The LiDAR attitude with its slow tilt drift against the IMU removed.
     *
     * Advances tilt_correction_ one step per call.
     *
     * @return The input unchanged until an IMU attitude has arrived.
     */
    Quaternion levelledAttitude(const Quaternion & lidar_attitude);

    /**
     * @brief Refreshes the transform from the LiDAR odometry's frame to the published body.
     *
     * Identity when lidar_body_frame_id_ is empty. Looked up per sample, so a corrected mount
     * or a moving joint in the chain is followed.
     *
     * @return False while the transform is unavailable.
     */
    bool lookUpLidarBodyOffset();
    /// The body height above the floor from the lowest foot in TF, levelled by @p tilt; nothing
    /// when no feet are configured or TF has none yet.
    std::optional<double> heightFromFeetInTf(const Quaternion & tilt);

    /// Drops every subscription, publisher, timer and TF object.
    void releaseResources();

    /**
     * @brief Shared tail of the position callbacks: staleness bookkeeping against a new stamp.
     */
    void noteSample(const rclcpp::Time & stamp);

    /**
     * @brief Publishes the transform chain and the odometry message once per new source stamp,
     *        unless the source is stale.
     */
    void onTimer();

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr base_state_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr lidar_odom_sub_;
    rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    // From configure to cleanup. The listener writes into the buffer, so it is declared after it.
    std::optional<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    std::optional<tf2_ros::Buffer> tf_buffer_;
    std::optional<tf2_ros::TransformListener> tf_listener_;
    rclcpp::TimerBase::SharedPtr timer_;

    OdometrySource source_ = OdometrySource::kFastLio;
    /// Topic the configured source reads; only one of the two subscriptions exists.
    std::string source_topic_;
    std::string odom_frame_id_;
    std::string base_frame_id_;
    /// Body link under base_frame_id_. Empty publishes one odom -> base_frame_id_ edge with the
    /// full pose; set, the pose is split into two edges (see GroundSplit).
    std::string body_frame_id_;
    /// Frame FAST-LIO reports the pose of: its IMU's (`imu_link`). Empty means the body itself.
    std::string lidar_body_frame_id_;
    std::vector<std::string> foot_frame_ids_;
    double sole_below_foot_m_ = 0.0;
    /// Beyond this the heading is ill-conditioned and the last good one is held instead.
    double max_tilt_rad_ = 0.0;
    double start_height_m_ = 0.0;
    double publish_rate_hz_ = 50.0;
    /// LiDAR odometry samples implying more than these, m/s and rad/s, are dropped as jumps.
    double max_speed_mps_ = 2.0;
    double max_yaw_rate_rps_ = 4.0;
    std::array<double, 36> pose_covariance_{};
    std::array<double, 36> twist_covariance_{};

    PlanarPose pose_;
    /// Height and full attitude, which PlanarPose cannot carry.
    double pose_z_ = 0.0;
    Quaternion orientation_;
    /// Nothing is published until a usable orientation has arrived.
    bool have_orientation_ = false;
    /// Latest validated IMU attitude: levels odom at the latch, then corrects FAST-LIO's tilt.
    Quaternion imu_orientation_;
    bool have_imu_orientation_ = false;
    /// Low-passed tilt error between FAST-LIO and the IMU, applied to every published attitude.
    Quaternion tilt_correction_;
    /// Per-sample slerp fraction toward the instantaneous error, from `tilt_correction_gain`.
    double tilt_correction_gain_ = 0.05;
    /// odom -> FAST-LIO's `camera_init`, which is wherever its IMU pointed at startup.
    Pose3d odom_from_lio_;
    bool lidar_origin_latched_ = false;
    /// Body offset from lidar_body_frame_id_, refreshed from TF per sample.
    Pose3d lio_body_from_base_;
    PlanarTwist world_twist_;
    bool have_sample_ = false;
    rclcpp::Time last_sample_stamp_;
    SourceWatchdog watchdog_;
    /// Throttling clock for the staleness warnings; the ROS clock freezes with the sim.
    rclcpp::Clock steady_clock_{RCL_STEADY_TIME};
};

}  // namespace sighthound_localization

#endif  // SIGHTHOUND_LOCALIZATION_ODOMETRY_PUBLISHER_NODE_HPP
