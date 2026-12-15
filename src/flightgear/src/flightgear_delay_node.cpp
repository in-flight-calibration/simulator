#include "flightgear_delay_node.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>

namespace {

std::vector<std::uint64_t> toMicroseconds(const std::vector<double>& seconds)
{
    std::vector<std::uint64_t> microseconds;

    for (const double s : seconds) {
        if (!std::isfinite(s) || s < 0.0) {
            throw std::invalid_argument("delay.time must be finite and not negative");
        }

        microseconds.push_back(static_cast<std::uint64_t>(std::llround(s * 1e6)));
    }

    return microseconds;
}

}

FlightgearDelayNode::FlightgearDelayNode()
    : Node("flightgear_delay_node"),
      _time_us(toMicroseconds(declare_parameter("delay.time", std::vector<double>{0.0}))),
      _value(declare_parameter("delay.value", std::vector<std::int64_t>{0})),
      _slew_rate(declare_parameter("delay.slew_rate", 200000.0))
{
    if (_time_us.empty() || _time_us.size() != _value.size()) {
        throw std::invalid_argument("delay.time and delay.value must be non-empty and of equal length");
    }

    for (std::size_t i = 1; i < _time_us.size(); ++i) {
        if (_time_us[i] < _time_us[i - 1]) {
            throw std::invalid_argument("delay.time must not decrease");
        }
    }

    if (!std::isfinite(_slew_rate) || _slew_rate <= 0.0) {
        throw std::invalid_argument("delay.slew_rate must be finite and positive");
    }

    _delay_pub = create_publisher<ifc_msgs::msg::Delay>(
        declare_parameter("fg.groundtruth.delay_topic", "/flightgear/groundtruth/delay"),
        rclcpp::QoS(1).reliable().transient_local());
    _status_sub = create_subscription<px4_msgs::msg::VehicleStatus>(
        declare_parameter("ap.vehicle_status_topic", "/fmu/out/vehicle_status"),
        rclcpp::SensorDataQoS(),
        std::bind(&FlightgearDelayNode::statusCallback, this, std::placeholders::_1));
    _attitude_sub = create_subscription<px4_msgs::msg::VehicleAttitude>(
        declare_parameter("ap.attitude_topic", "/fmu/out/vehicle_attitude"),
        rclcpp::SensorDataQoS(),
        std::bind(&FlightgearDelayNode::attitudeCallback, this, std::placeholders::_1));

    publish(delayAt(0));
}

double FlightgearDelayNode::delayAt(std::uint64_t time_us) const
{
    const auto approach = [](double from, double to, double step) {
        return from < to ? std::min(to, from + step) : std::max(to, from - step);
    };

    double delay = static_cast<double>(_value[0]);
    std::size_t i = 1;

    for (; i < _time_us.size() && _time_us[i] <= time_us; ++i) {
        const double step_s = static_cast<double>(_time_us[i] - _time_us[i - 1]) * 1e-6;
        delay = approach(delay, static_cast<double>(_value[i - 1]), _slew_rate * step_s);
    }

    const std::uint64_t since_us = time_us > _time_us[i - 1] ? time_us - _time_us[i - 1] : 0;
    return approach(delay, static_cast<double>(_value[i - 1]), _slew_rate * static_cast<double>(since_us) * 1e-6);
}

void FlightgearDelayNode::statusCallback(const px4_msgs::msg::VehicleStatus::SharedPtr msg)
{
    if (_takeoff_us || msg->takeoff_time == 0) {
        return;
    }

    _takeoff_us = msg->timestamp;
    RCLCPP_INFO(get_logger(), "Takeoff detected, delay schedule started");
}

void FlightgearDelayNode::attitudeCallback(const px4_msgs::msg::VehicleAttitude::SharedPtr msg)
{
    const std::uint64_t elapsed_us = _takeoff_us && msg->timestamp > *_takeoff_us ? msg->timestamp - *_takeoff_us : 0;
    publish(delayAt(elapsed_us));
}

void FlightgearDelayNode::publish(double delay_us)
{
    if (_published_us == delay_us) {
        return;
    }

    ifc_msgs::msg::Delay delay;
    delay.header.stamp = now();
    delay.status.value = ifc_msgs::msg::Status::VALID;
    delay.delay = -delay_us * 1e3;
    delay.delay_sd = 0.0;
    _delay_pub->publish(delay);
    _published_us = delay_us;
}
