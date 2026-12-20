// SPDX-License-Identifier: LGPL-2.1-or-later
// Tests of the mount motion model (no INDI needed). Run with ctest.

#include "../axis_model.h"

#include <cmath>
#include <cstdio>

static int failures = 0;

static void check_near(double actual, double expected, double tolerance, const char *what, int line)
{
    if (!(std::fabs(actual - expected) <= tolerance))
    {
        std::printf("line %d: %s: got %.10g, expected %.10g\n", line, what, actual, expected);
        failures++;
    }
}
#define CHECK_NEAR(actual, expected, tolerance) check_near((actual), (expected), (tolerance), #actual, __LINE__)

static const double ARCSEC = 1.0 / 3600;

static void test_instant_rates()
{
    MountModel mount(100);
    mount.setPosition(100, 45, 120);
    mount.command(100, 0.5, -1.0);
    CHECK_NEAR(mount.position(MountModel::ALT, 102), 46, 1e-12);
    CHECK_NEAR(mount.position(MountModel::AZ, 102), 118, 1e-12);
    CHECK_NEAR(mount.rate(MountModel::AZ, 101), -1.0, 1e-12);
    // A new command starts a new segment where the old one got to
    mount.command(104, -0.5, 1.0);
    CHECK_NEAR(mount.segmentStart(), 104, 0);
    CHECK_NEAR(mount.position(MountModel::ALT, 106), 46, 1e-12);
    CHECK_NEAR(mount.position(MountModel::AZ, 106), 118, 1e-12);
}

static void test_acceleration()
{
    MountModel mount(0);
    mount.setAcceleration(0, 2.0);  // deg/s^2
    mount.command(0, 0, 4.0);       // 2 s to reach 4 deg/s, 4 degrees on the way
    CHECK_NEAR(mount.rate(MountModel::AZ, 1), 2.0, 1e-12);
    CHECK_NEAR(mount.position(MountModel::AZ, 1), 1.0, 1e-12);
    CHECK_NEAR(mount.position(MountModel::AZ, 2), 4.0, 1e-12);
    CHECK_NEAR(mount.position(MountModel::AZ, 3), 8.0, 1e-12);
    // Reversal through zero during the ramp: from 2 deg/s at t=1 to -2 deg/s takes 2 s
    mount.command(1, 0, -2.0);
    CHECK_NEAR(mount.rate(MountModel::AZ, 2), 0.0, 1e-12);
    CHECK_NEAR(mount.position(MountModel::AZ, 2), 2.0, 1e-12);  // 1 + 2*1 - 1
    CHECK_NEAR(mount.position(MountModel::AZ, 3), 1.0, 1e-12);
    CHECK_NEAR(mount.position(MountModel::AZ, 5), -3.0, 1e-12);
    // The altitude axis didn't move
    CHECK_NEAR(mount.position(MountModel::ALT, 5), 0.0, 0);
}

static void test_rate_step_and_limit()
{
    MountModel mount(0);
    mount.rateStepArcsec = 0.25;
    mount.command(0, 10.1 * ARCSEC, -10.2 * ARCSEC);
    CHECK_NEAR(mount.rate(MountModel::ALT, 1) / ARCSEC, 10.0, 1e-9);
    CHECK_NEAR(mount.rate(MountModel::AZ, 1) / ARCSEC, -10.25, 1e-9);
    mount.command(1, 5.0, -5.0);  // Above 16384 arcsec/s
    CHECK_NEAR(mount.rate(MountModel::ALT, 2), 16384 * ARCSEC, 1e-12);
    CHECK_NEAR(mount.rate(MountModel::AZ, 2), -16384 * ARCSEC, 1e-12);
}

static void test_command_delay()
{
    MountModel mount(0);
    mount.rateDelay = 0.05;
    mount.command(10, 1.0, 0);
    CHECK_NEAR(mount.nextCommandTime(), 10.05, 1e-12);
    CHECK_NEAR(mount.rate(MountModel::ALT, 10.02), 0, 0);  // Not applied yet
    mount.update(10.02);
    CHECK_NEAR(mount.rate(MountModel::ALT, 10.02), 0, 0);
    mount.update(10.2);  // Applied at 10.05, not at 10.2
    CHECK_NEAR(mount.nextCommandTime(), -1, 0);
    CHECK_NEAR(mount.segmentStart(), 10.05, 1e-12);
    CHECK_NEAR(mount.position(MountModel::ALT, 11.05), 1.0, 1e-12);
}

static void test_halt_and_set_position()
{
    MountModel mount(0);
    mount.rateDelay = 1;
    mount.command(0, 1, 1);
    mount.update(2);
    mount.command(2, -1, -1);
    mount.halt(2.5);  // Stops at once and drops the pending command
    CHECK_NEAR(mount.position(MountModel::ALT, 10), 1.5, 1e-12);
    CHECK_NEAR(mount.nextCommandTime(), -1, 0);
    mount.command(10, 0, 0.5);
    mount.setPosition(10, 30, 200);
    CHECK_NEAR(mount.position(MountModel::AZ, 10), 200, 0);
    mount.update(11);
    CHECK_NEAR(mount.position(MountModel::AZ, 12), 200.5, 1e-12);  // Command applied at 11
}

int main()
{
    test_instant_rates();
    test_acceleration();
    test_rate_step_and_limit();
    test_command_delay();
    test_halt_and_set_position();
    if (failures)
        std::printf("%d failures\n", failures);
    else
        std::printf("All axis model tests passed\n");
    return failures ? 1 : 0;
}
