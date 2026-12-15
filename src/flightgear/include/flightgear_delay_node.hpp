#pragma once

#include <ifc_msgs/msg/delay.hpp>
#include <px4_msgs/msg/vehicle_attitude.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <rclcpp/rclcpp.hpp>

#include <cstdint>
#include <optional>
#include <vector>

class FlightgearDelayNode : public rclcpp::Node
{
public:
    FlightgearDelayNode();

private:
    std::vector<std::uint64_t> _time_us;
    std::vector<std::int64_t> _value;
    double _slew_rate;
    std::optional<std::uint64_t> _takeoff_us;
    std::optional<double> _published_us;

    rclcpp::Publisher<ifc_msgs::msg::Delay>::SharedPtr _delay_pub;
    rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr _status_sub;
    rclcpp::Subscription<px4_msgs::msg::VehicleAttitude>::SharedPtr _attitude_sub;

    double delayAt(std::uint64_t time_us) const;
    void statusCallback(const px4_msgs::msg::VehicleStatus::SharedPtr msg);
    void attitudeCallback(const px4_msgs::msg::VehicleAttitude::SharedPtr msg);
    void publish(double delay_us);
};
