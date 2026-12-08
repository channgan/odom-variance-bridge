#pragma once

#include <cstdint>
#include <nav_msgs/Odometry.h>
#include <odom_variance_bridge/position_consistency.hpp>

namespace odom_variance_bridge {

inline std::int8_t read_odometry_quality(lio_output::FlightResidualMonitor& monitor,
                                        const nav_msgs::Odometry& odom, int reset_counter,
                                        bool gate_valid, bool airborne_armed, bool measurement_corrected)
{
    if (gate_valid) {
        const auto& p = odom.pose.pose.position;
        const auto& q = odom.pose.pose.orientation;
        const auto& v = odom.twist.twist.linear;
        monitor.update_body(odom.header.stamp.toNSec(), reset_counter, {p.x, p.y, p.z},
                            {q.w, q.x, q.y, q.z}, {v.x, v.y, v.z},
                            airborne_armed, measurement_corrected);
    } else {
        monitor.interrupt();
    }
    return monitor.quality();
}

}  // namespace odom_variance_bridge
