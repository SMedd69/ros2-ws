#ifndef ROBOT_EVALUATION__ODOMETRY_BUFFER_HPP_
#define ROBOT_EVALUATION__ODOMETRY_BUFFER_HPP_

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include <deque>
#include <cstddef>

class OdometryBuffer
{
public:
    explicit OdometryBuffer(
        double max_duration = 5.0,
        std::size_t max_size = 10000
    );

    bool push(
        const nav_msgs::msg::Odometry& measurement
    );

    bool getBoundingMeasurements(
        const rclcpp::Time& timestamp,
        nav_msgs::msg::Odometry& before,
        nav_msgs::msg::Odometry& after
    ) const;

    bool getOldestTimestamp(
        rclcpp::Time& timestamp
    ) const;

    bool getLatestTimestamp(
        rclcpp::Time& timestamp
    ) const;

    std::size_t size() const;

    bool empty() const;

    void clear();

private:
    void prune();

    std::deque<nav_msgs::msg::Odometry> measurements_;

    double max_duration_;

    std::size_t max_size_;
};

#endif