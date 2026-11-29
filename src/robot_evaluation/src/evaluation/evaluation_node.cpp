#include "evaluation/evaluation_node.hpp"

#include <rclcpp/create_timer.hpp>

#include <chrono>
#include <functional>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <optional>

EvaluationNode::EvaluationNode()
    : Node("evaluation_node")
{
    source_timeout_ = this->declare_parameter<double>(
        "source_timeout", 1.0
    );

    if (!std::isfinite(source_timeout_) ||
        source_timeout_ <= 0.0)
    {
        throw std::invalid_argument(
            "Invalid source timeout"
        );
    }

    const double max_interpolation_gap =
        this->declare_parameter<double>(
            "max_interpolation_gap",
            0.1
        );

    max_pending_age_ =
        this->declare_parameter<double>(
            "max_pending_age",
            1.0
        );

    const auto max_pending_samples =
        this->declare_parameter<std::int64_t>(
            "max_pending_samples",
            500
        );

    const auto max_samples_per_cycle =
        this->declare_parameter<std::int64_t>(
            "max_samples_per_cycle",
            100
        );

    if (!std::isfinite(max_pending_age_) ||
        max_pending_age_ <= 0.0 ||
        max_pending_samples <= 0 ||
        max_samples_per_cycle <= 0)
    {
        throw std::invalid_argument(
            "Invalid synchronization parameters"
        );
    }

    max_pending_samples_ =
        static_cast<std::size_t>(max_pending_samples);

    max_samples_per_cycle_ =
        static_cast<std::size_t>(max_samples_per_cycle);

    synchronizer_ = OdometrySynchronizer(
        max_interpolation_gap
    );

    const double ground_truth_offset_x =
        this->declare_parameter<double>(
            "ground_truth_offset_x",
            -0.08
        );

    const double ground_truth_offset_y =
        this->declare_parameter<double>(
            "ground_truth_offset_y",
            0.0
        );

    const double ground_truth_offset_z =
        this->declare_parameter<double>(
            "ground_truth_offset_z",
            0.0
        );

    report_interval_ = this->declare_parameter<double>(
        "report_interval",
        5.0
    );

    const double minimum_linear_rmse =
        this->declare_parameter<double>(
            "minimum_linear_rmse",
            1e-4
        );

    const double minimum_angular_rmse =
        this->declare_parameter<double>(
            "minimum_angular_rmse",
            1e-4
        );

    metrics_ = EvaluationMetrics(
        minimum_linear_rmse,
        minimum_angular_rmse
    );

    RCLCPP_INFO(
        this->get_logger(),

        "Minimum reference RMSE"
        " | Linear: %.8f m"
        " | Angular: %.8f rad",

        minimum_linear_rmse,
        minimum_angular_rmse
    );

    if (!std::isfinite(report_interval_) ||
        report_interval_ < 0.1 ||
        report_interval_ > 3600.0)
    {
        throw std::invalid_argument(
            "report_interval must be between "
            "0.1 and 3600 seconds"
        );
    }

    aligner_ = OdometryAligner(
        ground_truth_offset_x,
        ground_truth_offset_y,
        ground_truth_offset_z
    );

    RCLCPP_INFO(
        this->get_logger(),
        "Ground Truth offset: (%.4f, %.4f, %.4f) m",
        ground_truth_offset_x,
        ground_truth_offset_y,
        ground_truth_offset_z
    );

    ground_truth_subscription_ =
        this->create_subscription<nav_msgs::msg::Odometry>(
            "/simulation/ground_truth/odometry",
            10,
            std::bind(
                &EvaluationNode::groundTruthCallback,
                this,
                std::placeholders::_1
            )
        );

    odometry_subscription_ =
        this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom",
            10,
            std::bind(
                &EvaluationNode::odometryCallback,
                this,
                std::placeholders::_1
            )
        );

    localization_subscription_ =
        this->create_subscription<nav_msgs::msg::Odometry>(
            "/localization/odometry",
            10,
            std::bind(
                &EvaluationNode::localizationCallback,
                this,
                std::placeholders::_1
            )
        );

    status_timer_ = this->create_wall_timer(
        std::chrono::seconds(1),
        std::bind(
            &EvaluationNode::statusTimerCallback,
            this
        )
    );

    synchronization_timer_ = rclcpp::create_timer(
        this,
        this->get_clock(),
        std::chrono::milliseconds(10),
        std::bind(
            &EvaluationNode::synchronizationTimerCallback,
            this
        )
    );

    report_timer_ = this->create_wall_timer(
        std::chrono::duration_cast<
            std::chrono::nanoseconds
        >(
            std::chrono::duration<double>(
                report_interval_
            )
        ),
        std::bind(
            &EvaluationNode::reportTimerCallback,
            this
        )
    );

    RCLCPP_INFO(
        this->get_logger(),
        "Evaluation node initialized"
    );

    RCLCPP_INFO(
        this->get_logger(),
        "Evaluation report interval: %.2f s",
        report_interval_
    );
}

void EvaluationNode::groundTruthCallback(
    const nav_msgs::msg::Odometry::SharedPtr msg)
{
    if (!updateSource(
        ground_truth_source_,
        *msg,
        "Ground Truth"))
    {
        return;
    }

    const rclcpp::Time timestamp(
        msg->header.stamp,
        RCL_ROS_TIME
    );

    ++reference_sample_count_;

    if (pending_timestamps_.size() >=
        max_pending_samples_)
    {
        pending_timestamps_.pop_front();

        ++overflow_sample_count_;
    }

    pending_timestamps_.push_back(timestamp);
}

void EvaluationNode::odometryCallback(
    nav_msgs::msg::Odometry::SharedPtr msg)
{
    updateSource(
        odometry_source_,
        *msg,
        "Odometry"
    );
}

void EvaluationNode::localizationCallback(
    nav_msgs::msg::Odometry::SharedPtr msg)
{
    updateSource(
        localization_source_,
        *msg,
        "Localization"
    );
}

bool EvaluationNode::updateSource(
    OdometrySource& source,
    const nav_msgs::msg::Odometry& msg,
    const char* source_name)
{
    ++source.message_count;

    if (!source.buffer.push(msg))
    {
        ++source.rejected_message_count;

        RCLCPP_WARN_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            2000,
            "%s measurement rejected: "
            "invalid or non-increasing timestamp",
            source_name
        );

        return false;
    }

    source.latest_measurement = msg;

    source.last_received =
        this->get_clock()->now();

    if (!source.available)
    {
        source.available = true;

        RCLCPP_INFO(
            this->get_logger(),
            "%s source detected",
            source_name
        );
    }

    return true;
}

void EvaluationNode::checkSource(
    OdometrySource& source,
    const char* source_name)
{
    if (!source.available)
    {
        return;
    }

    const double elapsed =
        (this->get_clock()->now() -
         source.last_received).seconds();

    if (elapsed < 0.0 || elapsed >= source_timeout_)
    {
        source.available = false;
        RCLCPP_WARN(this->get_logger(), "%s source lost or clock reset", source_name);
    }
}

void EvaluationNode::statusTimerCallback()
{
    checkSource(ground_truth_source_, "Ground Truth");
    checkSource(odometry_source_, "Odometry");
    checkSource(localization_source_, "Localization");

    RCLCPP_INFO(
        this->get_logger(),

        "GT [%s] | Buffer: %zu | Rejected: %llu || "
        "ODOM [%s] | Buffer: %zu | Rejected: %llu || "
        "EKF [%s] | Buffer: %zu | Rejected: %llu",

        ground_truth_source_.available ? "OK" : "LOST",
        ground_truth_source_.buffer.size(),
        static_cast<unsigned long long>(ground_truth_source_.rejected_message_count),

        odometry_source_.available ? "OK" : "LOST",
        odometry_source_.buffer.size(),
        static_cast<unsigned long long>(odometry_source_.rejected_message_count),

        localization_source_.available ? "OK" : "LOST",
        localization_source_.buffer.size(),
        static_cast<unsigned long long>(localization_source_.rejected_message_count)
    );

    const std::uint64_t completed =
        synchronized_sample_count_ +
        expired_sample_count_ +
        failed_sample_count_ +
        overflow_sample_count_;

    const double success_rate =
        completed > 0
            ? 100.0 *
                static_cast<double>(synchronized_sample_count_) /
                static_cast<double>(completed)
            : 0.0;

    RCLCPP_INFO(
        this->get_logger(),
        "Synchronization | "
        "References: %llu | "
        "Success: %llu | "
        "Pending: %zu | "
        "Expired: %llu | "
        "Failed: %llu | "
        "Overflow: %llu | "
        "Rate: %.2f%%",
        static_cast<unsigned long long>(reference_sample_count_),
        static_cast<unsigned long long>(synchronized_sample_count_),
        pending_timestamps_.size(),
        static_cast<unsigned long long>(expired_sample_count_),
        static_cast<unsigned long long>(failed_sample_count_),
        static_cast<unsigned long long>(overflow_sample_count_),
        success_rate
    );

    const std::uint64_t alignment_total = aligned_sample_count_ + alignment_failed_count_;

    const double alignment_rate =
        alignment_total > 0
            ? 100.0 *
                static_cast<double>(aligned_sample_count_) /
                static_cast<double>(alignment_total)
            : 0.0;

    RCLCPP_INFO(
        this->get_logger(),

        "Alignment | Initialized: [%s]"
        " | Success: %llu"
        " | Failed: %llu"
        " | Rate: %.2f%%",

        aligner_.isInitialized()
            ? "YES"
            : "NO",

        static_cast<unsigned long long>(aligned_sample_count_),
        static_cast<unsigned long long>(alignment_failed_count_),

        alignment_rate
    );

    const std::uint64_t evaluation_total = evaluated_sample_count_ + evaluation_failed_count_;

    const double evaluation_rate =
        evaluation_total > 0
        ? 100.0 *
            static_cast<double>(evaluated_sample_count_) /
            static_cast<double>(evaluation_total)
        : 0.0;

    RCLCPP_INFO(
        this->get_logger(),

        "Evaluation"
        " | Success: %llu"
        " | Failed: %llu"
        " | Rate: %.2f%%",

        static_cast<unsigned long long>(evaluated_sample_count_),
        static_cast<unsigned long long>(evaluation_failed_count_),

        evaluation_rate
    );

    const std::uint64_t metrics_accepted =
        metrics_.count();

    const std::uint64_t metrics_total =
        metrics_accepted + metrics_rejected_count_;

    const double metrics_rate =
        metrics_total > 0
        ? 100.0 *
            static_cast<double>(metrics_accepted) /
            static_cast<double>(metrics_total)
        : 0.0;

    RCLCPP_INFO(
        this->get_logger(),

        "Metrics | Accepted: %llu"
        " | Rejected: %llu"
        " | Rate: %.2f%%",

        static_cast<unsigned long long>(
            metrics_accepted
        ),

        static_cast<unsigned long long>(
            metrics_rejected_count_
        ),

        metrics_rate
    );
}

void EvaluationNode::synchronizationTimerCallback()
{
    const rclcpp::Time now =
        this->get_clock()->now();

    // Detect backward clock jumps.
    if (synchronization_clock_initialized_ &&
        now < last_synchronization_time_)
    {
        resetSynchronization();

        last_synchronization_time_ = now;

        return;
    }

    last_synchronization_time_ = now;

    synchronization_clock_initialized_ = true;

    std::size_t processed = 0;

    while (!pending_timestamps_.empty() &&
           processed < max_samples_per_cycle_)
    {
        const rclcpp::Time timestamp =
            pending_timestamps_.front();

        const double age =
            (now - timestamp).seconds();

        // The ROS clock may temporarily lag
        // behind a received measurement.
        if (age < 0.0)
        {
            break;
        }

        // Expire measurements waiting too long.
        if (age > max_pending_age_)
        {
            pending_timestamps_.pop_front();

            ++expired_sample_count_;
            ++processed;

            continue;
        }

        rclcpp::Time oldest{
            0, 0, RCL_ROS_TIME
        };

        rclcpp::Time latest{
            0, 0, RCL_ROS_TIME
        };

        // Wait until all three sources
        // share a common time range.
        if (!synchronizer_.getCommonTimeRange(
            ground_truth_source_.buffer,
            odometry_source_.buffer,
            localization_source_.buffer,
            oldest,
            latest))
        {
            break;
        }

        // The required historical data
        // is no longer available.
        if (timestamp < oldest)
        {
            pending_timestamps_.pop_front();

            ++expired_sample_count_;
            ++processed;

            continue;
        }

        // Wait for newer measurements.
        if (timestamp > latest)
        {
            break;
        }

        SynchronizedSample sample;

        const bool success =
            synchronizer_.synchronize(
                ground_truth_source_.buffer,
                odometry_source_.buffer,
                localization_source_.buffer,
                timestamp,
                sample
            );

        pending_timestamps_.pop_front();

        ++processed;

        if (!success)
        {
            ++failed_sample_count_;

            continue;
        }

        ++synchronized_sample_count_;

        processSynchronizedSample(sample);
    }
}

void EvaluationNode::processSynchronizedSample(
    const SynchronizedSample& sample
)
{
    if (!aligner_.isInitialized())
    {
        if (!aligner_.initialize(sample))
        {
            alignment_failed_count_++;

            RCLCPP_WARN_THROTTLE(
                this->get_logger(),
                *this->get_clock(),
                2000,
                "Failed to initialize spatial alignment"
            );

            return;
        }

        RCLCPP_INFO(
            this->get_logger(),
            "Spatial alignment initialized at %.6f s",
            sample.timestamp.seconds()
        );
    }

    AlignedSample aligned_sample;

    if (!aligner_.align(
            sample,
            aligned_sample))
    {
        alignment_failed_count_++;

        RCLCPP_WARN_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            2000,
            "Failed to align synchronized sample"
        );

        return;
    }

    aligned_sample_count_++;

    processAlignedSample(
        aligned_sample
    );
}

void EvaluationNode::processAlignedSample(const AlignedSample& sample)
{
    EvaluationSample evaluation_sample;

    if (!error_calculator_.calculate(sample, evaluation_sample))
    {
        evaluation_failed_count_++;
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Failed to calculate odometry errors");

        return;
    }

    evaluated_sample_count_++;

    processEvaluationSample(evaluation_sample);
}

void EvaluationNode::processEvaluationSample(
    const EvaluationSample& sample
)
{
    // Update cumulative evaluation metrics.
    if (!metrics_.add(sample))
    {
        metrics_rejected_count_++;

        RCLCPP_WARN_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            2000,
            "Failed to update evaluation metrics"
        );

        return;
    }

    constexpr double RAD_TO_DEG =
        180.0 / 3.14159265358979323846;

    const auto& odometry_error =
        sample.odometry_error;

    const auto& localization_error =
        sample.localization_error;

    RCLCPP_INFO_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        1000,

        "EVALUATION | t: %.6f"

        " | ODOM: [Position: %.6f m,"
        " Longitudinal: %+.6f m,"
        " Lateral: %+.6f m,"
        " Yaw: %+.3f deg]"

        " | EKF: [Position: %.6f m,"
        " Longitudinal: %+.6f m,"
        " Lateral: %+.6f m,"
        " Yaw: %+.3f deg]",

        sample.aligned_sample.timestamp.seconds(),

        odometry_error.position,
        odometry_error.longitudinal,
        odometry_error.lateral,
        odometry_error.yaw * RAD_TO_DEG,

        localization_error.position,
        localization_error.longitudinal,
        localization_error.lateral,
        localization_error.yaw * RAD_TO_DEG
    );
}

void EvaluationNode::resetSynchronization()
{
    RCLCPP_WARN(
        this->get_logger(),
        "Resetting synchronization state"
    );

    ground_truth_source_ = OdometrySource{};

    odometry_source_ = OdometrySource{};

    localization_source_ = OdometrySource{};

    pending_timestamps_.clear();

    aligner_.reset();

    aligned_sample_count_ = 0;
    alignment_failed_count_ = 0;

    evaluated_sample_count_ = 0;
    evaluation_failed_count_ = 0;

    metrics_.reset();
    metrics_rejected_count_ = 0;

    reference_sample_count_ = 0;

    synchronized_sample_count_ = 0;

    expired_sample_count_ = 0;

    failed_sample_count_ = 0;

    overflow_sample_count_ = 0;

    synchronization_clock_initialized_ = false;
}

void EvaluationNode::reportTimerCallback()
{
    if (metrics_.empty())
    {
        return;
    }

    const auto report = metrics_.getReport();

    logEvaluationReport(report);
}

void EvaluationNode::logEvaluationReport(
    const EvaluationReport& report
)
{
    constexpr double RAD_TO_DEG =
        180.0 / 3.14159265358979323846;

    std::ostringstream stream;

    stream << std::fixed
           << std::setprecision(6);

    const auto formatImprovement =
        [](const std::optional<double>& value)
        -> std::string
    {
        if (!value.has_value())
        {
            return "N/A";
        }

        std::ostringstream output;

        output << std::fixed
               << std::setprecision(2)
               << std::showpos
               << value.value()
               << " %";

        return output.str();
    };

    const auto appendMetric =
        [&stream, &formatImprovement](
            const char* name,
            const StatisticsSummary& odometry,
            const StatisticsSummary& localization,
            const std::optional<double>& improvement,
            double scale,
            const char* unit
        )
    {
        stream << "\n"
               << name
               << " (" << unit << ")\n";

        stream << std::left
               << std::setw(20) << "Metric"
               << std::right
               << std::setw(16) << "ODOM"
               << std::setw(16) << "EKF"
               << "\n";

        stream << std::string(52, '-')
               << "\n";

        const auto appendRow =
            [&stream, scale](
                const char* label,
                double odometry_value,
                double localization_value
            )
        {
            stream << std::left
                   << std::setw(20) << label

                   << std::right
                   << std::setw(16)
                   << odometry_value * scale

                   << std::setw(16)
                   << localization_value * scale

                   << "\n";
        };

        appendRow(
            "RMSE",
            odometry.rmse,
            localization.rmse
        );

        appendRow(
            "MAE",
            odometry.mae,
            localization.mae
        );

        appendRow(
            "Mean",
            odometry.mean,
            localization.mean
        );

        appendRow(
            "Std deviation",
            odometry.standard_deviation,
            localization.standard_deviation
        );

        appendRow(
            "Max absolute",
            odometry.max_absolute,
            localization.max_absolute
        );

        appendRow(
            "Final error",
            odometry.last,
            localization.last
        );

        stream << "RMSE improvement: "
               << formatImprovement(improvement)
               << "\n";
    };

    stream << "\n"
           << std::string(60, '=')
           << "\n";

    stream << "              ROBOT EVALUATION REPORT\n";

    stream << std::string(60, '=')
           << "\n";

    stream << "Samples:         "
           << report.count
           << "\n";

    stream << "Rejected:        "
           << metrics_rejected_count_
           << "\n";

    stream << "Start timestamp: "
           << report.start_timestamp.seconds()
           << " s\n";

    stream << "End timestamp:   "
           << report.end_timestamp.seconds()
           << " s\n";

    stream << "Duration:        "
           << report.duration
           << " s\n";

    appendMetric(
        "POSITION ERROR",
        report.odometry.position,
        report.localization.position,
        report.improvement.position,
        1.0,
        "m"
    );

    appendMetric(
        "LONGITUDINAL ERROR",
        report.odometry.longitudinal,
        report.localization.longitudinal,
        report.improvement.longitudinal,
        1.0,
        "m"
    );

    appendMetric(
        "LATERAL ERROR",
        report.odometry.lateral,
        report.localization.lateral,
        report.improvement.lateral,
        1.0,
        "m"
    );

    appendMetric(
        "YAW ERROR",
        report.odometry.yaw,
        report.localization.yaw,
        report.improvement.yaw,
        RAD_TO_DEG,
        "deg"
    );

    stream << std::string(60, '=');

    RCLCPP_INFO(
        this->get_logger(),
        "%s",
        stream.str().c_str()
    );
}