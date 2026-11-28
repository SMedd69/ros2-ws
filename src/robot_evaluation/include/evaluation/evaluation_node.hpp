#ifndef ROBOT_EVALUATION__EVALUATION_NODE_HPP_
#define ROBOT_EVALUATION__EVALUATION_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include "evaluation/odometry_buffer.hpp"
#include "evaluation/odometry_synchronizer.hpp"
#include "evaluation/synchronized_sample.hpp"
#include "evaluation/odometry_aligner.hpp"
#include "evaluation/aligned_sample.hpp"
#include "evaluation/odometry_error_calculator.hpp"
#include "evaluation/evaluation_sample.hpp"
#include "evaluation/evaluation_metrics.hpp"
#include "evaluation/evaluation_report.hpp"

#include <deque>
#include <cstddef>
#include <cstdint>

class EvaluationNode : public rclcpp::Node
{
public:
  EvaluationNode();

private:
    struct OdometrySource
    {
        nav_msgs::msg::Odometry latest_measurement{};

        rclcpp::Time last_received{
            0, 0, RCL_ROS_TIME
        };

        bool available{false};

        std::uint64_t message_count{0};

        std::uint64_t rejected_message_count{0};

        OdometryBuffer buffer{5.0, 10000};
    };

  void groundTruthCallback(
      nav_msgs::msg::Odometry::SharedPtr msg);

  void odometryCallback(
      nav_msgs::msg::Odometry::SharedPtr msg);

  void localizationCallback(
      nav_msgs::msg::Odometry::SharedPtr msg);

  bool updateSource(
        OdometrySource& source,
        const nav_msgs::msg::Odometry& msg,
        const char* source_name
    );

    void synchronizationTimerCallback();

    void processSynchronizedSample(const SynchronizedSample& sample);
    void processAlignedSample(const AlignedSample& sample);
    void processEvaluationSample(const EvaluationSample& sample);
    void reportTimerCallback();

    void logEvaluationReport(const EvaluationReport& report);

    void resetSynchronization();

    void checkSource(OdometrySource &source, const char *source_name);

    void statusTimerCallback();

    // Subscribers
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr ground_truth_subscription_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_subscription_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr localization_subscription_;

    // Sources
    OdometrySource ground_truth_source_;
    OdometrySource odometry_source_;
    OdometrySource localization_source_;

    // Timers
    rclcpp::TimerBase::SharedPtr status_timer_;

    // Parameters
    double source_timeout_;

  // Synchronization
    OdometrySynchronizer synchronizer_;
    OdometryAligner aligner_;
    OdometryErrorCalculator error_calculator_;
    EvaluationMetrics metrics_;

    std::deque<rclcpp::Time> pending_timestamps_;

    rclcpp::TimerBase::SharedPtr synchronization_timer_;

    // Configuration
    double max_pending_age_{1.0};

    std::size_t max_pending_samples_{500};

    std::size_t max_samples_per_cycle_{100};

    // Statistics
    std::uint64_t reference_sample_count_{0};

    std::uint64_t synchronized_sample_count_{0};

    std::uint64_t expired_sample_count_{0};

    std::uint64_t failed_sample_count_{0};

    std::uint64_t overflow_sample_count_{0};

    std::uint64_t aligned_sample_count_{0};
    std::uint64_t alignment_failed_count_{0};

    std::uint64_t evaluated_sample_count_{0};
    std::uint64_t evaluation_failed_count_{0};

    std::uint64_t metrics_rejected_count_{0};

    // Clock monitoring
    rclcpp::Time last_synchronization_time_{
        0, 0, RCL_ROS_TIME
    };

    rclcpp::TimerBase::SharedPtr report_timer_;
    double report_interval_{5.0};

    bool synchronization_clock_initialized_{false};
};

#endif