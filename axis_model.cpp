// SPDX-License-Identifier: LGPL-2.1-or-later
#include "axis_model.h"

#include <algorithm>
#include <cmath>

namespace
{
/// Time the rate takes to go from v0 to target, and the direction of the change.
void ramp(const AxisModel &axis, double &duration, double &direction)
{
    double change = axis.target - axis.v0;
    if (axis.acceleration <= 0 || change == 0)
    {
        duration = 0;
        direction = 0;
        return;
    }
    duration = std::fabs(change) / axis.acceleration;
    direction = change > 0 ? 1 : -1;
}
}

double AxisModel::position(double t) const
{
    double dt = t - t0;
    double duration, direction;
    ramp(*this, duration, direction);
    if (dt <= 0)
        return p0 + v0 * dt;
    if (duration == 0)
        return p0 + target * dt;
    if (dt <= duration)
        return p0 + v0 * dt + 0.5 * direction * acceleration * dt * dt;
    return p0 + v0 * duration + 0.5 * direction * acceleration * duration * duration + target * (dt - duration);
}

double AxisModel::rate(double t) const
{
    double dt = t - t0;
    double duration, direction;
    ramp(*this, duration, direction);
    if (dt <= 0)
        return v0;
    if (dt >= duration)
        return target;
    return v0 + direction * acceleration * dt;
}

void AxisModel::rebase(double t)
{
    double p = position(t), v = rate(t);
    t0 = t;
    p0 = p;
    v0 = v;
}

MountModel::MountModel(double t)
{
    for (auto &axis : axes)
        axis.t0 = t;
}

void MountModel::rebase(double t)
{
    for (auto &axis : axes)
        axis.rebase(t);
}

double MountModel::quantise(double rate) const
{
    if (rateStepArcsec > 0)
        rate = std::round(rate * 3600 / rateStepArcsec) * rateStepArcsec / 3600;
    return std::clamp(rate, -maxRate, maxRate);
}

void MountModel::command(double now, double altRate, double azRate)
{
    pending.push_back({now + std::max(rateDelay, 0.0), quantise(altRate), quantise(azRate)});
    update(now);
}

bool MountModel::update(double now)
{
    bool changed = false;
    while (!pending.empty() && pending.front().time <= now)
    {
        const Command &command = pending.front();
        rebase(command.time);
        axes[ALT].target = command.altRate;
        axes[AZ].target = command.azRate;
        pending.pop_front();
        changed = true;
    }
    return changed;
}

void MountModel::setPosition(double now, double alt, double az)
{
    update(now);
    rebase(now);
    axes[ALT].p0 = alt;
    axes[AZ].p0 = az;
}

void MountModel::halt(double now)
{
    pending.clear();
    rebase(now);
    for (auto &axis : axes)
        axis.v0 = axis.target = 0;
}

void MountModel::setAcceleration(double now, double degreesPerSecond2)
{
    update(now);
    rebase(now);
    for (auto &axis : axes)
        axis.acceleration = std::max(degreesPerSecond2, 0.0);
}

double MountModel::nextCommandTime() const
{
    return pending.empty() ? -1 : pending.front().time;
}
