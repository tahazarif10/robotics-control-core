#include "robotics_control/localization.hpp"
#include "robotics_control/odometry.hpp"

#include <cmath>
#include <exception>
#include <fstream>
#include <functional>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

using namespace robotics_control;

namespace {

void expect_true(bool condition, const std::string& message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void expect_near(double actual, double expected, double tolerance, const std::string& message) {
    if (std::abs(actual - expected) > tolerance) {
        throw std::runtime_error(message + ": actual=" + std::to_string(actual) + " expected=" + std::to_string(expected));
    }
}

void expect_finite_covariance(const LocalizationCovariance& covariance) {
    for (double value : covariance) {
        expect_true(std::isfinite(value), "covariance entries must remain finite");
    }
    for (std::size_t row = 0U; row < 3U; ++row) {
        expect_true(covariance[row * 3U + row] >= 0.0, "covariance diagonal must remain non-negative");
        for (std::size_t column = row + 1U; column < 3U; ++column) {
            expect_near(covariance[row * 3U + column], covariance[column * 3U + row], 1e-10,
                        "covariance must remain symmetric");
        }
    }
    const double xx = covariance[0];
    const double xy = covariance[1];
    const double xh = covariance[2];
    const double yy = covariance[4];
    const double yh = covariance[5];
    const double hh = covariance[8];
    expect_true(xx * yy - xy * xy >= -1e-12, "x/y covariance minor must remain non-negative");
    expect_true(xx * hh - xh * xh >= -1e-12, "x/yaw covariance minor must remain non-negative");
    expect_true(yy * hh - yh * yh >= -1e-12, "y/yaw covariance minor must remain non-negative");
    const double determinant = xx * (yy * hh - yh * yh) - xy * (xy * hh - xh * yh) +
                               xh * (xy * yh - xh * yy);
    expect_true(determinant >= -1e-12, "covariance determinant must remain non-negative");
}

void test_predict_integrates_straight_and_curved_motion() {
    LocalizationFilter filter;
    expect_true(filter.predict({20U, 0.1, 0.1}) == LocalizationStatus::accepted,
                "straight wheel sample should be accepted");
    expect_near(filter.estimate().pose.x, 0.1, 1e-12, "straight x");
    expect_near(filter.estimate().pose.y, 0.0, 1e-12, "straight y");

    expect_true(filter.predict({40U, 0.05, 0.15}) == LocalizationStatus::accepted,
                "curved wheel sample should be accepted");
    expect_true(filter.estimate().pose.y > 0.0, "positive wheel differential should turn left");
    expect_finite_covariance(filter.estimate().covariance);
}

void test_predict_rejects_nonfinite_and_nonmonotonic_samples_without_mutation() {
    LocalizationFilter filter;
    const auto initial = filter.estimate();
    expect_true(filter.predict({20U, std::numeric_limits<double>::quiet_NaN(), 0.1}) ==
                    LocalizationStatus::rejected_invalid_input,
                "NaN wheel travel must be rejected");
    expect_true(filter.predict({0U, 0.1, 0.1}) == LocalizationStatus::rejected_timestamp,
                "duplicate timestamp must be rejected");
    expect_true(filter.predict({20U, 0.1, 0.1}) == LocalizationStatus::accepted,
                "valid sample after rejected samples must still be accepted");
    expect_near(filter.estimate().pose.x, 0.1, 1e-12, "rejected samples must not mutate pose");
    expect_near(initial.pose.x, 0.0, 1e-12, "snapshot should remain independent");
}

void test_heading_update_corrects_yaw_and_wraps_innovation() {
    LocalizationFilter filter;
    expect_true(filter.update_heading({0U, 0.5, 0.01}) == LocalizationStatus::accepted,
                "initial heading observation should be accepted");
    expect_true(filter.estimate().pose.yaw > 0.0 && filter.estimate().pose.yaw < 0.5,
                "Kalman update should move yaw toward the observation");

    filter.reset({0.0, 0.0, 3.13}, 100U);
    expect_true(filter.update_heading({100U, -3.13, 0.01}) == LocalizationStatus::accepted,
                "heading update across the +/-pi boundary should be accepted");
    expect_true(std::abs(std::abs(filter.estimate().pose.yaw) - 3.14159265358979323846) < 0.03,
                "wrapped heading innovation should take the short angular path");
}

void test_heading_update_rejects_outlier_and_bad_timestamps() {
    LocalizationFilter filter;
    const Pose2D before = filter.estimate().pose;
    expect_true(filter.update_heading({0U, 1.5, 0.01}) == LocalizationStatus::rejected_outlier,
                "large heading innovation should be gated");
    expect_near(filter.estimate().pose.yaw, before.yaw, 1e-12, "outlier must not mutate estimate");
    expect_true(filter.update_heading({1U, 0.0, 0.01}) == LocalizationStatus::rejected_timestamp,
                "future heading timestamp must be rejected");
    expect_true(filter.update_heading({0U, 0.0, 0.0}) == LocalizationStatus::rejected_invalid_input,
                "zero measurement variance must be rejected");
    expect_true(filter.update_heading({0U, std::numeric_limits<double>::infinity(), 0.01}) ==
                    LocalizationStatus::rejected_invalid_input,
                "non-finite heading must be rejected");
}

void test_heading_update_rejects_duplicate_accepted_timestamp() {
    LocalizationFilter filter;
    expect_true(filter.update_heading({0U, 0.01, 0.01}) == LocalizationStatus::accepted,
                "first observation at current timestamp should be accepted");
    expect_true(filter.update_heading({0U, 0.02, 0.01}) == LocalizationStatus::rejected_timestamp,
                "duplicate accepted heading timestamp must be rejected");
}

void test_reset_restores_pose_timestamp_and_configured_covariance() {
    LocalizationFilter filter;
    expect_true(filter.predict({20U, 0.2, 0.2}) == LocalizationStatus::accepted, "setup prediction");
    expect_true(filter.update_heading({20U, 0.1, 0.01}) == LocalizationStatus::accepted, "setup correction");
    filter.reset({1.0, -2.0, 7.0}, 500U);
    expect_near(filter.estimate().pose.x, 1.0, 1e-12, "reset x");
    expect_near(filter.estimate().pose.y, -2.0, 1e-12, "reset y");
    expect_true(filter.estimate().pose.yaw >= -3.14159265358979323846 &&
                    filter.estimate().pose.yaw < 3.14159265358979323846,
                "reset yaw must be normalized");
    expect_true(filter.estimate().timestamp_ms == 500U, "reset timestamp");
    expect_near(filter.estimate().covariance[0], filter.config().initial_position_variance_m2, 1e-12,
                "reset x variance");
    expect_near(filter.estimate().covariance[8], filter.config().initial_heading_variance_rad2, 1e-12,
                "reset yaw variance");
    expect_true(filter.update_heading({500U, filter.estimate().pose.yaw, 0.01}) == LocalizationStatus::accepted,
                "reset must clear duplicate-observation history");
}

void test_constructor_rejects_invalid_configuration() {
    bool threw = false;
    try {
        static_cast<void>(LocalizationFilter({0.0, 0.002, 0.01, 0.04, 3.0}));
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    expect_true(threw, "zero track width must be rejected");

    threw = false;
    try {
        static_cast<void>(LocalizationFilter({}, {0.0, 0.0, std::numeric_limits<double>::infinity()}));
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    expect_true(threw, "non-finite initial pose must be rejected");
}

struct ReplayMetrics {
    double raw_position_rmse{};
    double filtered_position_rmse{};
    double raw_heading_rmse{};
    double filtered_heading_rmse{};
    double final_x{};
    double final_y{};
    double final_yaw{};
    std::size_t accepted_headings{};
    std::size_t rejected_outliers{};
    std::size_t missing_headings{};
    std::size_t samples{};
};

[[nodiscard]] std::vector<std::string> split_csv_row(const std::string& row) {
    std::vector<std::string> fields;
    std::stringstream stream(row);
    std::string field;
    while (std::getline(stream, field, ',')) {
        fields.push_back(field);
    }
    if (!row.empty() && row.back() == ',') {
        fields.emplace_back();
    }
    return fields;
}

[[nodiscard]] ReplayMetrics run_replay_fixture(const std::string& fixture_path) {
    std::ifstream input(fixture_path);
    expect_true(input.good(), "checked-in localization replay fixture must be readable");

    std::string row;
    expect_true(static_cast<bool>(std::getline(input, row)), "fixture must contain a header");

    constexpr double track_width_m = 0.42;
    LocalizationFilter filter({track_width_m, 0.002, 0.01, 0.04, 3.0});
    DifferentialDriveOdometry raw_odometry(track_width_m);
    ReplayMetrics metrics;
    double raw_squared_error_sum = 0.0;
    double filtered_squared_error_sum = 0.0;
    double raw_heading_squared_error_sum = 0.0;
    double filtered_heading_squared_error_sum = 0.0;

    while (std::getline(input, row)) {
        if (row.empty()) {
            continue;
        }
        const auto fields = split_csv_row(row);
        expect_true(fields.size() == 8U, "fixture row must have exactly eight columns");

        const auto timestamp_ms = static_cast<std::uint64_t>(std::stoull(fields[0]));
        const double left_distance_m = std::stod(fields[1]);
        const double right_distance_m = std::stod(fields[2]);
        const double true_x_m = std::stod(fields[5]);
        const double true_y_m = std::stod(fields[6]);
        const double true_yaw_rad = std::stod(fields[7]);

        expect_true(filter.predict({timestamp_ms, left_distance_m, right_distance_m}) == LocalizationStatus::accepted,
                    "all fixture wheel samples must be accepted");
        const Pose2D raw_pose = raw_odometry.update(left_distance_m, right_distance_m);

        if (!fields[3].empty()) {
            const double heading_rad = std::stod(fields[3]);
            const double variance_rad2 = std::stod(fields[4]);
            const LocalizationStatus status = filter.update_heading({timestamp_ms, heading_rad, variance_rad2});
            if (status == LocalizationStatus::accepted) {
                ++metrics.accepted_headings;
            } else if (status == LocalizationStatus::rejected_outlier) {
                ++metrics.rejected_outliers;
            } else {
                throw std::runtime_error("fixture heading update returned an unexpected rejection status");
            }
        } else {
            ++metrics.missing_headings;
        }

        const double raw_error = std::hypot(raw_pose.x - true_x_m, raw_pose.y - true_y_m);
        const double filtered_error = std::hypot(filter.estimate().pose.x - true_x_m,
                                                 filter.estimate().pose.y - true_y_m);
        raw_squared_error_sum += raw_error * raw_error;
        filtered_squared_error_sum += filtered_error * filtered_error;
        const double raw_heading_error = normalize_angle(raw_pose.yaw - true_yaw_rad);
        const double filtered_heading_error = normalize_angle(filter.estimate().pose.yaw - true_yaw_rad);
        raw_heading_squared_error_sum += raw_heading_error * raw_heading_error;
        filtered_heading_squared_error_sum += filtered_heading_error * filtered_heading_error;
        expect_true(std::isfinite(true_yaw_rad), "fixture ground-truth yaw must be finite");
        expect_finite_covariance(filter.estimate().covariance);
        ++metrics.samples;
    }

    expect_true(metrics.samples >= 300U, "long replay must contain at least 300 samples");
    metrics.raw_position_rmse = std::sqrt(raw_squared_error_sum / static_cast<double>(metrics.samples));
    metrics.filtered_position_rmse = std::sqrt(filtered_squared_error_sum / static_cast<double>(metrics.samples));
    metrics.raw_heading_rmse = std::sqrt(raw_heading_squared_error_sum / static_cast<double>(metrics.samples));
    metrics.filtered_heading_rmse = std::sqrt(filtered_heading_squared_error_sum / static_cast<double>(metrics.samples));
    metrics.final_x = filter.estimate().pose.x;
    metrics.final_y = filter.estimate().pose.y;
    metrics.final_yaw = filter.estimate().pose.yaw;
    return metrics;
}

void test_deterministic_sensor_replay_converges_and_rejects_outliers(const std::string& fixture_path) {
    const ReplayMetrics first = run_replay_fixture(fixture_path);
    const ReplayMetrics second = run_replay_fixture(fixture_path);

    expect_true(first.filtered_position_rmse < first.raw_position_rmse * 0.25,
                "filtered position RMSE should be substantially lower than raw odometry RMSE");
    expect_true(first.filtered_heading_rmse < first.raw_heading_rmse * 0.50,
                "filtered heading RMSE should be substantially lower than raw odometry RMSE");
    expect_true(first.rejected_outliers >= 3U, "replay should reject the injected heading outliers");
    expect_true(first.missing_headings >= 20U, "replay should include heading-sensor dropouts");
    expect_true(first.accepted_headings > 50U, "replay should accept valid heading observations");
    expect_true(first.samples == second.samples, "replay sample count must be deterministic");
    expect_near(first.raw_position_rmse, second.raw_position_rmse, 1e-12, "raw replay RMSE determinism");
    expect_near(first.filtered_position_rmse, second.filtered_position_rmse, 1e-12,
                "filtered replay RMSE determinism");
    expect_near(first.raw_heading_rmse, second.raw_heading_rmse, 1e-12, "raw heading RMSE determinism");
    expect_near(first.filtered_heading_rmse, second.filtered_heading_rmse, 1e-12,
                "filtered heading RMSE determinism");
    expect_near(first.final_x, second.final_x, 1e-12, "replay final x determinism");
    expect_near(first.final_y, second.final_y, 1e-12, "replay final y determinism");
    expect_near(first.final_yaw, second.final_yaw, 1e-12, "replay final yaw determinism");

    std::cout << "replay_samples=" << first.samples << '\n'
              << "heading_accepted=" << first.accepted_headings << '\n'
              << "heading_outliers_rejected=" << first.rejected_outliers << '\n'
              << "heading_dropouts=" << first.missing_headings << '\n'
              << "raw_position_rmse_m=" << first.raw_position_rmse << '\n'
              << "filtered_position_rmse_m=" << first.filtered_position_rmse << '\n'
              << "raw_heading_rmse_rad=" << first.raw_heading_rmse << '\n'
              << "filtered_heading_rmse_rad=" << first.filtered_heading_rmse << '\n';
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 2) {
        std::cerr << "usage: robotics_control_localization_tests <replay-fixture.csv>\n";
        return 2;
    }
    const std::string fixture_path = argv[1];
    const std::vector<std::pair<std::string, std::function<void()>>> tests{
        {"predict_integrates_straight_and_curved_motion", test_predict_integrates_straight_and_curved_motion},
        {"predict_rejects_nonfinite_and_nonmonotonic_samples_without_mutation",
         test_predict_rejects_nonfinite_and_nonmonotonic_samples_without_mutation},
        {"heading_update_corrects_yaw_and_wraps_innovation", test_heading_update_corrects_yaw_and_wraps_innovation},
        {"heading_update_rejects_outlier_and_bad_timestamps", test_heading_update_rejects_outlier_and_bad_timestamps},
        {"heading_update_rejects_duplicate_accepted_timestamp", test_heading_update_rejects_duplicate_accepted_timestamp},
        {"reset_restores_pose_timestamp_and_configured_covariance",
         test_reset_restores_pose_timestamp_and_configured_covariance},
        {"constructor_rejects_invalid_configuration", test_constructor_rejects_invalid_configuration},
        {"deterministic_sensor_replay_converges_and_rejects_outliers",
         [&fixture_path] { test_deterministic_sensor_replay_converges_and_rejects_outliers(fixture_path); }},
    };

    std::size_t passed = 0U;
    for (const auto& [name, test] : tests) {
        try {
            test();
            ++passed;
            std::cout << "[PASS] " << name << '\n';
        } catch (const std::exception& error) {
            std::cerr << "[FAIL] " << name << ": " << error.what() << '\n';
        }
    }

    std::cout << "localization_tests_passed=" << passed << '/' << tests.size() << '\n';
    return passed == tests.size() ? 0 : 1;
}
