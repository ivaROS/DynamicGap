#include <gtest/gtest.h>
#include <cmath>
#include <limits>

#include <dynamic_gap/utils/PedestrianVisibility.h>

using dynamic_gap::isPedestrianVisible;
using dynamic_gap::kScanPedestrianRadius;

namespace
{
    // rto's laser: 512 beams over the full circle, every beam open to range_max
    sensor_msgs::LaserScan openScan(const float rangeMax = 5.0f)
    {
        sensor_msgs::LaserScan scan;
        scan.angle_min = -M_PI;
        scan.angle_max = M_PI;
        scan.angle_increment = 2.0 * M_PI / 512;
        scan.range_min = 0.0f;
        scan.range_max = rangeMax;
        scan.ranges.assign(512, rangeMax);
        return scan;
    }

    int beamAt(const sensor_msgs::LaserScan & scan, const float theta)
    {
        return static_cast<int>(std::lround((theta - scan.angle_min) / scan.angle_increment)) % 512;
    }

    // something at distance range across [theta - halfWidth, theta + halfWidth]
    void block(sensor_msgs::LaserScan & scan, const float theta, const float halfWidth, const float range)
    {
        for (float t = theta - halfWidth; t <= theta + halfWidth; t += scan.angle_increment / 2)
            scan.ranges[(beamAt(scan, t) + 512) % 512] = range;
    }
}

TEST(PedestrianVisibility, OpenViewWithinRange)
{
    sensor_msgs::LaserScan scan = openScan();
    scan.ranges[beamAt(scan, 0.0f)] = 2.0f - kScanPedestrianRadius; // the beam hits the pedestrian's near edge
    EXPECT_TRUE(isPedestrianVisible(2.0f, 0.0f, scan));
}

TEST(PedestrianVisibility, BeyondRangeIsHidden)
{
    sensor_msgs::LaserScan scan = openScan(5.0f);
    EXPECT_FALSE(isPedestrianVisible(6.0f, 0.0f, scan));
    EXPECT_TRUE(isPedestrianVisible(5.1f, 0.0f, scan)); // near edge 4.8 m is within range
}

TEST(PedestrianVisibility, BehindWallIsHidden)
{
    sensor_msgs::LaserScan scan = openScan();
    const float theta = static_cast<float>(M_PI / 2);
    block(scan, theta, 0.5f, 1.0f); // a wall 1 m away to the left, wider than the pedestrian
    EXPECT_FALSE(isPedestrianVisible(0.0f, 3.0f, scan));
}

TEST(PedestrianVisibility, BehindOtherPedestrianIsHidden)
{
    sensor_msgs::LaserScan scan = openScan();
    // a nearer pedestrian 1.5 m ahead covers the far one at 4 m (it subtends a wider angle)
    block(scan, 0.0f, std::asin(kScanPedestrianRadius / 1.5f), 1.5f - kScanPedestrianRadius);
    EXPECT_FALSE(isPedestrianVisible(4.0f, 0.0f, scan));
    EXPECT_TRUE(isPedestrianVisible(1.5f, 0.0f, scan));
}

TEST(PedestrianVisibility, PartlyHiddenIsVisible)
{
    sensor_msgs::LaserScan scan = openScan();
    // a wall edge covers the left half of a pedestrian 3 m ahead; its right edge is still seen
    const float halfWidth = std::asin(kScanPedestrianRadius / 3.0f);
    block(scan, halfWidth / 2, halfWidth / 2 + 0.01f, 1.0f);
    EXPECT_TRUE(isPedestrianVisible(3.0f, 0.0f, scan));
}

TEST(PedestrianVisibility, WrapsAroundBehindTheRobot)
{
    sensor_msgs::LaserScan scan = openScan();
    // straight behind is where the scan's first and last beams meet
    block(scan, static_cast<float>(M_PI), 0.3f, 1.0f);
    EXPECT_FALSE(isPedestrianVisible(-3.0f, 0.0f, scan));
    scan = openScan();
    EXPECT_TRUE(isPedestrianVisible(-3.0f, 0.0f, scan));
}

TEST(PedestrianVisibility, ScanTimingOffsetStillVisible)
{
    sensor_msgs::LaserScan scan = openScan();
    // the scan is a little older than the pedestrian state: the pedestrian moved 5 cm away
    // from the robot since its return, so its edge now lies 5 cm beyond the beam's end
    scan.ranges[beamAt(scan, 0.0f)] = 2.0f - kScanPedestrianRadius - 0.05f;
    EXPECT_TRUE(isPedestrianVisible(2.0f, 0.0f, scan));
}

TEST(PedestrianVisibility, NoReturnCountsAsOpen)
{
    sensor_msgs::LaserScan scan = openScan();
    scan.ranges.assign(512, std::numeric_limits<float>::infinity());
    EXPECT_TRUE(isPedestrianVisible(2.0f, 1.0f, scan));
}

TEST(PedestrianVisibility, EmptyScanShowsEverything)
{
    sensor_msgs::LaserScan scan;
    EXPECT_TRUE(isPedestrianVisible(10.0f, 0.0f, scan));
}

TEST(PedestrianVisibility, PartialScanOutsideFieldOfViewIsHidden)
{
    sensor_msgs::LaserScan scan;
    scan.angle_min = -M_PI / 2;
    scan.angle_max = M_PI / 2;
    scan.angle_increment = M_PI / 180;
    scan.range_max = 5.0f;
    scan.ranges.assign(180, 5.0f);
    EXPECT_TRUE(isPedestrianVisible(2.0f, 0.0f, scan));
    EXPECT_FALSE(isPedestrianVisible(-2.0f, 0.0f, scan)); // behind a front-facing laser
}
