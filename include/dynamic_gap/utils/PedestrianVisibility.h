#pragma once

#include <algorithm>
#include <cmath>

#include <sensor_msgs/LaserScan.h>

namespace dynamic_gap
{
    // Pedestrian body radius in the laser scan (ends 0.30 m before a pedestrian's center)
    constexpr float kScanPedestrianRadius = 0.30f;

    inline bool isPedestrianVisible(const float x, const float y,
                                    const sensor_msgs::LaserScan & scan,
                                    const float pedRadius = kScanPedestrianRadius,
                                    const float tolerance = 0.1f)
    {
        const int numBeams = static_cast<int>(scan.ranges.size());
        if (numBeams == 0 || !(scan.angle_increment > 0.0f))
            return true;

        const float dist = std::hypot(x, y);
        if (dist <= pedRadius)
            // overlaps the robot
            return true;

        const float nearEdge = dist - pedRadius;
        if (nearEdge > scan.range_max)
            // out of range
            return false;

        const float theta = std::atan2(y, x);
        const float halfWidth = std::asin(std::min(1.0f, pedRadius / dist));

        // a scan covering the full circle wraps around, otherwise beams outside it do not exist
        const float coverage = scan.angle_increment * numBeams;
        const bool fullCircle = coverage >= 2.0f * static_cast<float>(M_PI) - 1e-3f;

        const int lo = static_cast<int>(std::floor((theta - halfWidth - scan.angle_min) / scan.angle_increment));
        const int hi = static_cast<int>(std::ceil((theta + halfWidth - scan.angle_min) / scan.angle_increment));

        for (int i = lo; i <= hi; i++)
        {
            int idx = i;
            if (fullCircle)
                idx = ((i % numBeams) + numBeams) % numBeams;
            else if (idx < 0 || idx >= numBeams)
                continue;

            float range = scan.ranges[idx];
            if (!std::isfinite(range))
                range = scan.range_max;

            if (range >= nearEdge - tolerance)
                return true;
        }

        // every beam towards it falls short, occluded
        return false;
    }
}
