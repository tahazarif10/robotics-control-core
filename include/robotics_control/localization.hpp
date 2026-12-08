#pragma once

#include "robotics_control/types.hpp"

#include <array>
#include <cstdint>

namespace robotics_control {

// Row-major covariance for the [x (m), y (m), yaw (rad)] state.
using LocalizationCovariance = std::array<double, 9>;

struct WheelOdometrySample {
    std::uint64_t timestamp_ms{};
    double left_distance_m{};
    double right_distance_m{};
};

struct HeadingObservation {
    std::uint64_t timestamp_ms{};
    double heading_rad{};
    double variance_rad2{};
};

struct LocalizationEstimate {
    Pose2D pose{};
    LocalizationCovariance covariance{};
    std::uint64_t timestamp_ms{};
};

struct LocalizationConfig {
    double track_width_m{0.42};
    double wheel_distance_stddev_m{0.002};
    double initial_position_variance_m2{0.01};
    double initial_heading_variance_rad2{0.04};
    double heading_gate_sigma{3.0};
};

enum class LocalizationStatus {
    accepted,
    rejected_invalid_input,
    rejected_timestamp,
    rejected_outlier,
};

// A deterministic, middleware-independent EKF for differential-drive odometry
// fused with timestamp-aligned scalar heading observations.
class LocalizationFilter {
public:
    explicit LocalizationFilter(LocalizationConfig config = {}, Pose2D initial_pose = {},
                                std::uint64_t initial_timestamp_ms = 0U);

    // Integrates wheel-distance increments. Timestamps must be strictly increasing.
    [[nodiscard]] LocalizationStatus predict(const WheelOdometrySample& sample);

    // Applies one heading observation at the current estimate timestamp.
    // Delayed, future, or duplicate accepted timestamps are rejected.
    [[nodiscard]] LocalizationStatus update_heading(const HeadingObservation& observation);

    // Resets pose, timestamp, and covariance to the configured initial uncertainty.
    void reset(Pose2D pose = {}, std::uint64_t timestamp_ms = 0U);

    [[nodiscard]] const LocalizationEstimate& estimate() const noexcept { return estimate_; }
    [[nodiscard]] const LocalizationConfig& config() const noexcept { return config_; }

private:
    [[nodiscard]] LocalizationCovariance initial_covariance() const noexcept;

    LocalizationConfig config_;
    LocalizationEstimate estimate_;
    bool has_heading_observation_{};
    std::uint64_t last_heading_timestamp_ms_{};
};

}  // namespace robotics_control
