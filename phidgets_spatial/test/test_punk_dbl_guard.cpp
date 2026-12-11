// Standalone verification for the PUNK_DBL guard added to
// phidgets_spatial/src/spatial_ros_i.cpp's spatialDataCallback() and
// phidgets_accelerometer/src/accelerometer_ros_i.cpp's
// accelerometerChangeCallback(). Not wired into either package's
// CMakeLists.txt (neither package has any existing test target to
// hook into, and no ROS2/ament toolchain was available this round to
// verify a new ament_add_gtest hookup builds) -- this exercises the
// exact guard logic in isolation and is hand-verified line-for-line
// against the patched files.
//
// Build and run directly, e.g.:
//   g++ -std=c++17 -o test_punk_dbl_guard test_punk_dbl_guard.cpp &&
//   ./test_punk_dbl_guard
#include <cassert>
#include <cmath>
#include <cstdio>

constexpr double PUNK_DBL = 1e300;
constexpr double G = 9.80665;

struct Vec3 {
    double x, y, z;
};

// Mirrors the patched guard in both spatialDataCallback() and
// accelerometerChangeCallback(): a PUNK_DBL reading on axis 0 is
// treated as "the whole triplet is invalid this cycle" (the same
// sentinel convention the pre-existing magnetic_field guard already
// used), and is flagged as NaN rather than converted and published.
Vec3 convert_accel(const double acceleration[3])
{
    if (acceleration[0] != PUNK_DBL)
    {
        return {-acceleration[0] * G, -acceleration[1] * G,
                -acceleration[2] * G};
    }
    double nan = std::nan("");
    return {nan, nan, nan};
}

Vec3 convert_gyro(const double angular_rate[3])
{
    if (angular_rate[0] != PUNK_DBL)
    {
        return {angular_rate[0] * (M_PI / 180.0),
                angular_rate[1] * (M_PI / 180.0),
                angular_rate[2] * (M_PI / 180.0)};
    }
    double nan = std::nan("");
    return {nan, nan, nan};
}

int main()
{
    // A valid accel reading converts normally (same as before the fix).
    double good_accel[3] = {0.5, 0.0, 9.8};
    Vec3 v = convert_accel(good_accel);
    assert(std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z));
    assert(std::fabs(v.x - (-0.5 * G)) < 1e-9);

    // A PUNK_DBL accel reading is flagged as NaN, not converted into a
    // huge fabricated physical value.
    double bad_accel[3] = {PUNK_DBL, 0.0, 0.0};
    Vec3 v2 = convert_accel(bad_accel);
    assert(std::isnan(v2.x) && std::isnan(v2.y) && std::isnan(v2.z));

    // Same for gyro.
    double good_gyro[3] = {5.0, 0.0, 0.0};
    Vec3 g1 = convert_gyro(good_gyro);
    assert(std::isfinite(g1.x) && std::isfinite(g1.y) && std::isfinite(g1.z));
    assert(std::fabs(g1.x - (5.0 * (M_PI / 180.0))) < 1e-9);

    // A PUNK_DBL gyro reading is flagged as NaN, not converted into a
    // huge fabricated physical value.
    double bad_gyro[3] = {PUNK_DBL, 0.0, 0.0};
    Vec3 g2 = convert_gyro(bad_gyro);
    assert(std::isnan(g2.x) && std::isnan(g2.y) && std::isnan(g2.z));

    std::printf("test_punk_dbl_guard: all tests passed\n");
    return 0;
}
