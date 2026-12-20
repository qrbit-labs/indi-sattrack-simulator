// SPDX-License-Identifier: LGPL-2.1-or-later
/*
    Motion model of a two-axis (altitude/azimuth) mount driven by rate commands.

    Each axis moves at its current rate and changes towards its commanded (target) rate with a limited
    acceleration (0 = at once). Positions are computed analytically, so they are exact at any time: no stepping.
    Both axes always start a new motion segment at the same time, so the state of the mount is described by one
    segment start time and, for each axis, the position and rate at that time and the target rate.

    Rate commands can be delayed (the time a serial command takes to reach the motors), rounded to a rate step (the
    resolution of the mount's rate commands) and clamped to a maximum rate.

    Units: degrees, degrees per second, seconds (any time scale; the driver uses POSIX time).
*/

#pragma once

#include <deque>

class AxisModel
{
    public:
        /// Position at time t (degrees).
        double position(double t) const;
        /// Rate at time t (degrees/second).
        double rate(double t) const;
        /// Start a new segment at time t from the current motion.
        void rebase(double t);

        double t0 {0};             ///< Segment start time
        double p0 {0};             ///< Position at t0
        double v0 {0};             ///< Rate at t0
        double target {0};         ///< Commanded rate, reached with the acceleration limit
        double acceleration {0};   ///< Degrees/second^2, 0 = rate changes at once
};

class MountModel
{
    public:
        enum Axis { ALT = 0, AZ = 1 };

        explicit MountModel(double t = 0);

        /// Command axis rates (degrees/second) at time now. They take effect after the rate delay, rounded to the rate
        /// step and clamped to the maximum rate.
        void command(double now, double altRate, double azRate);
        /// Apply the commands due by time now. Returns true if the motion changed (a new segment started).
        bool update(double now);
        /// Put the axes at a position at once, keeping their motion.
        void setPosition(double now, double alt, double az);
        /// Stop both axes at once, dropping commands not yet applied.
        void halt(double now);

        void setAcceleration(double now, double degreesPerSecond2);
        double acceleration() const { return axes[ALT].acceleration; }
        /// Seconds between a command and its effect.
        double rateDelay {0};
        /// Resolution of rate commands, arcseconds/second (0 = exact).
        double rateStepArcsec {0};
        /// Fastest rate, degrees/second.
        double maxRate {16384.0 / 3600};

        /// The rate a command for this rate would set (rounded and clamped).
        double quantise(double rate) const;
        /// Time of the next command not yet applied, or a negative number if there is none.
        double nextCommandTime() const;

        double position(Axis axis, double t) const { return axes[axis].position(t); }
        double rate(Axis axis, double t) const { return axes[axis].rate(t); }
        const AxisModel &axis(Axis axis) const { return axes[axis]; }
        /// Start of the current segment (the same for both axes).
        double segmentStart() const { return axes[ALT].t0; }

    private:
        struct Command
        {
            double time;
            double altRate;
            double azRate;
        };
        void rebase(double t);

        AxisModel axes[2];
        std::deque<Command> pending;
};
