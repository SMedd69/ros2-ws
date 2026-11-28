#include "evaluation/odometry_buffer.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <stdexcept>

OdometryBuffer::OdometryBuffer(double max_duration, std::size_t max_size)
    : max_duration_(max_duration),
      max_size_(max_size)
{
  if (!std::isfinite(max_duration_) || max_duration_ <= 0.0)
  {
    throw std::invalid_argument("Invalid buffer duration");
  }

  if (max_size_ < 2)
  {
    throw std::invalid_argument("Buffer must contain at least two measurements");
  }
}

bool OdometryBuffer::push(const nav_msgs::msg::Odometry &measurement)
{
  if (measurement.header.stamp.sec < 0 ||
      measurement.header.stamp.nanosec >= 1000000000U)
  {
    return false;
  }

  const rclcpp::Time timestamp(
      measurement.header.stamp,
      RCL_ROS_TIME);

  if (!measurements_.empty())
  {
    const rclcpp::Time latest_timestamp(
        measurements_.back().header.stamp,
        RCL_ROS_TIME);

    if (timestamp <= latest_timestamp)
    {
        return false;
    }
  }

  measurements_.push_back(measurement);

  prune();

  return true;
}

void OdometryBuffer::prune()
{
  if (measurements_.empty())
  {
    return;
  }

  const rclcpp::Time latest_timestamp(measurements_.back().header.stamp, RCL_ROS_TIME);

  while (!measurements_.empty())
  {
    const rclcpp::Time oldest_timestamp(measurements_.front().header.stamp, RCL_ROS_TIME);

    const double duration = (latest_timestamp - oldest_timestamp).seconds();

    if (duration <= max_duration_ && measurements_.size() <= max_size_)
    {
      break;
    }

    measurements_.pop_front();
  }
}

bool OdometryBuffer::getBoundingMeasurements(
    const rclcpp::Time &timestamp,
    nav_msgs::msg::Odometry &before,
    nav_msgs::msg::Odometry &after) const
{
  if (measurements_.empty())
  {
    return false;
  }

  const rclcpp::Time oldest_timestamp(
      measurements_.front().header.stamp,
      RCL_ROS_TIME);

  const rclcpp::Time latest_timestamp(
      measurements_.back().header.stamp,
      RCL_ROS_TIME);

  if (timestamp.get_clock_type() != RCL_ROS_TIME)
  {
    return false;
  }

  if (timestamp < oldest_timestamp ||
      timestamp > latest_timestamp)
  {
    return false;
  }

  const auto it = std::lower_bound(
      measurements_.begin(),
      measurements_.end(),
      timestamp,

      [](const nav_msgs::msg::Odometry &measurement,
         const rclcpp::Time &target)
      {
        return rclcpp::Time(
                   measurement.header.stamp,
                   RCL_ROS_TIME) < target;
      });

  if (it == measurements_.end())
  {
    return false;
  }

  const rclcpp::Time found_timestamp(
      it->header.stamp,
      RCL_ROS_TIME);

  if (found_timestamp == timestamp)
  {
    before = *it;
    after = *it;

    return true;
  }

  if (it == measurements_.begin())
  {
    return false;
  }

  before = *std::prev(it);
  after = *it;

  return true;
}

bool OdometryBuffer::getOldestTimestamp(
    rclcpp::Time &timestamp) const
{
  if (measurements_.empty())
  {
    return false;
  }

  timestamp = rclcpp::Time(
      measurements_.front().header.stamp,
      RCL_ROS_TIME);

  return true;
}

bool OdometryBuffer::getLatestTimestamp(
    rclcpp::Time &timestamp) const
{
  if (measurements_.empty())
  {
    return false;
  }

  timestamp = rclcpp::Time(
      measurements_.back().header.stamp,
      RCL_ROS_TIME);

  return true;
}

std::size_t OdometryBuffer::size() const
{
  return measurements_.size();
}

bool OdometryBuffer::empty() const
{
  return measurements_.empty();
}

void OdometryBuffer::clear()
{
  measurements_.clear();
}