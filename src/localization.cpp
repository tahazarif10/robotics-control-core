#include "robotics_control/localization.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace robotics_control {
namespace {

using Matrix3 = LocalizationCovariance;

[[nodiscard]] Matrix3 multiply(const Matrix3& lhs, const Matrix3& rhs) noexcept {
    Matrix3 result{};
    for (std::size_t row = 0U; row < 3U; ++row) {
        for (std::size_t column = 0U; column < 3U; ++column) {
            for (std::size_t inner = 0U; inner < 3U; ++inner) {
                result[row * 3U + column] += lhs[row * 3U + inner] * rhs[inner * 3U + column];
            }
        }
    }
    return result;
}

[[nodiscard]] Matrix3 transpose(const Matrix3& matrix) noexcept {
    return Matrix3{matrix[0], matrix[3], matrix[6], matrix[1], matrix[4], matrix[7], matrix[2], matrix[5], matrix[8]};
}

[[nodiscard]] bool is_finite(const Matrix3& matrix) noexcept {
    return std::all_of(matrix.begin(), matrix.end(), [](double value) { return std::isfinite(value); });
}

[[nodiscard]] Matrix3 symmetrize(Matrix3 matrix) noexcept {
    for (std::size_t row = 0U; row < 3U; ++row) {
        for (std::size_t column = row + 1U; column < 3U; ++column) {
            const double average = 0.5 * (matrix[row * 3U + column] + matrix[column * 3U + row]);
            matrix[row * 3U + column] = average;
            matrix[column * 3U + row] = average;
        }
    }
    return matrix;
}

[[nodiscard]] bool valid_covariance(const Matrix3& matrix) noexcept {
    if (!is_finite(matrix)) {
        return false;
    }
    constexpr double symmetry_tolerance = 1e-10;
    constexpr double positive_semidefinite_tolerance = 1e-12;
    for (std::size_t row = 0U; row < 3U; ++row) {
        if (matrix[row * 3U + row] < -positive_semidefinite_tolerance) {
            return false;
        }
        for (std::size_t column = row + 1U; column < 3U; ++column) {
            if (std::abs(matrix[row * 3U + column] - matrix[column * 3U + row]) > symmetry_tolerance) {
                return false;
            }
        }
    }

    const double scale = *std::max_element(matrix.begin(), matrix.end(),
        [](double lhs, double rhs) { return std::abs(lhs) < std::abs(rhs); });
    const double magnitude = std::abs(scale);
    if (magnitude == 0.0) {
        return true;
    }
    const double xx = matrix[0] / magnitude;
    const double xy = matrix[1] / magnitude;
    const double xh = matrix[2] / magnitude;
    const double yy = matrix[4] / magnitude;
    const double yh = matrix[5] / magnitude;
    const double hh = matrix[8] / magnitude;
    const double determinant = xx * (yy * hh - yh * yh) - xy * (xy * hh - xh * yh) +
                               xh * (xy * yh - xh * yy);
    return xx * yy - xy * xy >= -positive_semidefinite_tolerance &&
           xx * hh - xh * xh >= -positive_semidefinite_tolerance &&
           yy * hh - yh * yh >= -positive_semidefinite_tolerance &&
           determinant >= -positive_semidefinite_tolerance;
}

struct ArcMotion {
    double dx{};
    double dy{};
    double sinc{};
    double sinc_derivative{};
    double midpoint_yaw{};
};

[[nodiscard]] ArcMotion integrate_arc(double distance_m, double heading_delta_rad, double yaw_rad) noexcept {
    double sinc = 1.0;
    double sinc_derivative = 0.0;
    if (std::abs(heading_delta_rad) < 1e-5) {
        const double squared = heading_delta_rad * heading_delta_rad;
        sinc = 1.0 - squared / 24.0 + squared * squared / 1920.0;
        sinc_derivative = -heading_delta_rad / 12.0 + heading_delta_rad * squared / 480.0;
    } else {
        const double half_delta = 0.5 * heading_delta_rad;
        sinc = 2.0 * std::sin(half_delta) / heading_delta_rad;
        sinc_derivative = (heading_delta_rad * std::cos(half_delta) - 2.0 * std::sin(half_delta)) /
                          (heading_delta_rad * heading_delta_rad);
    }

    const double midpoint_yaw = yaw_rad + 0.5 * heading_delta_rad;
    const double scale = distance_m * sinc;
    return ArcMotion{scale * std::cos(midpoint_yaw), scale * std::sin(midpoint_yaw), sinc, sinc_derivative,
                     midpoint_yaw};
}

[[nodiscard]] bool finite_pose(const Pose2D& pose) noexcept {
    return std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.yaw);
}

}  // namespace

LocalizationFilter::LocalizationFilter(LocalizationConfig config, Pose2D initial_pose,
                                       std::uint64_t initial_timestamp_ms)
    : config_(config) {
    if (!std::isfinite(config_.track_width_m) || config_.track_width_m <= 0.0 ||
        !std::isfinite(config_.wheel_distance_stddev_m) || config_.wheel_distance_stddev_m < 0.0 ||
        !std::isfinite(config_.initial_position_variance_m2) || config_.initial_position_variance_m2 <= 0.0 ||
        !std::isfinite(config_.initial_heading_variance_rad2) || config_.initial_heading_variance_rad2 <= 0.0 ||
        !std::isfinite(config_.heading_gate_sigma) || config_.heading_gate_sigma <= 0.0) {
        throw std::invalid_argument("invalid localization configuration");
    }
    if (!std::isfinite(1.0 / config_.track_width_m) ||
        !std::isfinite(config_.wheel_distance_stddev_m * config_.wheel_distance_stddev_m) ||
        !std::isfinite(config_.heading_gate_sigma * config_.heading_gate_sigma)) {
        throw std::invalid_argument("localization configuration exceeds numeric range");
    }
    reset(initial_pose, initial_timestamp_ms);
}

LocalizationCovariance LocalizationFilter::initial_covariance() const noexcept {
    return LocalizationCovariance{config_.initial_position_variance_m2, 0.0, 0.0,
                                   0.0, config_.initial_position_variance_m2, 0.0,
                                   0.0, 0.0, config_.initial_heading_variance_rad2};
}

void LocalizationFilter::reset(Pose2D pose, std::uint64_t timestamp_ms) {
    if (!finite_pose(pose)) {
        throw std::invalid_argument("initial localization pose must be finite");
    }
    pose.yaw = normalize_angle(pose.yaw);
    estimate_ = LocalizationEstimate{pose, initial_covariance(), timestamp_ms};
    has_heading_observation_ = false;
    last_heading_timestamp_ms_ = 0U;
}

LocalizationStatus LocalizationFilter::predict(const WheelOdometrySample& sample) {
    if (!std::isfinite(sample.left_distance_m) || !std::isfinite(sample.right_distance_m)) {
        return LocalizationStatus::rejected_invalid_input;
    }
    if (sample.timestamp_ms <= estimate_.timestamp_ms) {
        return LocalizationStatus::rejected_timestamp;
    }

    const double distance_m = 0.5 * (sample.left_distance_m + sample.right_distance_m);
    const double heading_delta_rad = (sample.right_distance_m - sample.left_distance_m) / config_.track_width_m;
    if (!std::isfinite(distance_m) || !std::isfinite(heading_delta_rad)) {
        return LocalizationStatus::rejected_invalid_input;
    }

    const ArcMotion motion = integrate_arc(distance_m, heading_delta_rad, estimate_.pose.yaw);
    const Pose2D candidate_pose{estimate_.pose.x + motion.dx, estimate_.pose.y + motion.dy,
                                 normalize_angle(estimate_.pose.yaw + heading_delta_rad)};
    if (!finite_pose(candidate_pose) || !std::isfinite(motion.sinc) || !std::isfinite(motion.sinc_derivative)) {
        return LocalizationStatus::rejected_invalid_input;
    }

    // State Jacobian for [x, y, yaw] and wheel-distance noise Jacobian.
    const Matrix3 state_jacobian{1.0, 0.0, -motion.dy,
                                 0.0, 1.0, motion.dx,
                                 0.0, 0.0, 1.0};

    const double dx_d_distance = motion.sinc * std::cos(motion.midpoint_yaw);
    const double dy_d_distance = motion.sinc * std::sin(motion.midpoint_yaw);
    const double dx_d_heading = distance_m * (motion.sinc_derivative * std::cos(motion.midpoint_yaw) -
                                               0.5 * motion.sinc * std::sin(motion.midpoint_yaw));
    const double dy_d_heading = distance_m * (motion.sinc_derivative * std::sin(motion.midpoint_yaw) +
                                               0.5 * motion.sinc * std::cos(motion.midpoint_yaw));
    const double inverse_track = 1.0 / config_.track_width_m;
    const std::array<double, 6> wheel_jacobian{
        0.5 * dx_d_distance - inverse_track * dx_d_heading,
        0.5 * dx_d_distance + inverse_track * dx_d_heading,
        0.5 * dy_d_distance - inverse_track * dy_d_heading,
        0.5 * dy_d_distance + inverse_track * dy_d_heading,
        -inverse_track,
        inverse_track};

    Matrix3 candidate_covariance = multiply(multiply(state_jacobian, estimate_.covariance),
                                            transpose(state_jacobian));
    const double wheel_variance = config_.wheel_distance_stddev_m * config_.wheel_distance_stddev_m;
    for (std::size_t row = 0U; row < 3U; ++row) {
        for (std::size_t column = 0U; column < 3U; ++column) {
            candidate_covariance[row * 3U + column] += wheel_variance *
                (wheel_jacobian[row * 2U] * wheel_jacobian[column * 2U] +
                 wheel_jacobian[row * 2U + 1U] * wheel_jacobian[column * 2U + 1U]);
        }
    }
    candidate_covariance = symmetrize(candidate_covariance);
    if (!valid_covariance(candidate_covariance)) {
        return LocalizationStatus::rejected_invalid_input;
    }

    estimate_.pose = candidate_pose;
    estimate_.covariance = candidate_covariance;
    estimate_.timestamp_ms = sample.timestamp_ms;
    return LocalizationStatus::accepted;
}

LocalizationStatus LocalizationFilter::update_heading(const HeadingObservation& observation) {
    if (!std::isfinite(observation.heading_rad) || !std::isfinite(observation.variance_rad2) ||
        observation.variance_rad2 <= 0.0) {
        return LocalizationStatus::rejected_invalid_input;
    }
    if (observation.timestamp_ms != estimate_.timestamp_ms ||
        (has_heading_observation_ && observation.timestamp_ms <= last_heading_timestamp_ms_)) {
        return LocalizationStatus::rejected_timestamp;
    }

    const double innovation = normalize_angle(observation.heading_rad - estimate_.pose.yaw);
    const double innovation_variance = estimate_.covariance[8] + observation.variance_rad2;
    if (!std::isfinite(innovation) || !std::isfinite(innovation_variance) || innovation_variance <= 0.0) {
        return LocalizationStatus::rejected_invalid_input;
    }

    const double normalized_innovation = innovation * innovation / innovation_variance;
    const double gate_squared = config_.heading_gate_sigma * config_.heading_gate_sigma;
    if (!std::isfinite(normalized_innovation) || normalized_innovation > gate_squared) {
        return LocalizationStatus::rejected_outlier;
    }

    const std::array<double, 3> kalman_gain{estimate_.covariance[2] / innovation_variance,
                                           estimate_.covariance[5] / innovation_variance,
                                           estimate_.covariance[8] / innovation_variance};
    const Pose2D candidate_pose{estimate_.pose.x + kalman_gain[0] * innovation,
                                estimate_.pose.y + kalman_gain[1] * innovation,
                                normalize_angle(estimate_.pose.yaw + kalman_gain[2] * innovation)};
    if (!finite_pose(candidate_pose)) {
        return LocalizationStatus::rejected_invalid_input;
    }

    Matrix3 residual_jacobian{1.0, 0.0, -kalman_gain[0],
                              0.0, 1.0, -kalman_gain[1],
                              0.0, 0.0, 1.0 - kalman_gain[2]};
    Matrix3 candidate_covariance = multiply(multiply(residual_jacobian, estimate_.covariance),
                                            transpose(residual_jacobian));
    for (std::size_t row = 0U; row < 3U; ++row) {
        for (std::size_t column = 0U; column < 3U; ++column) {
            candidate_covariance[row * 3U + column] +=
                kalman_gain[row] * observation.variance_rad2 * kalman_gain[column];
        }
    }
    candidate_covariance = symmetrize(candidate_covariance);
    if (!valid_covariance(candidate_covariance)) {
        return LocalizationStatus::rejected_invalid_input;
    }

    estimate_.pose = candidate_pose;
    estimate_.covariance = candidate_covariance;
    has_heading_observation_ = true;
    last_heading_timestamp_ms_ = observation.timestamp_ms;
    return LocalizationStatus::accepted;
}

}  // namespace robotics_control
