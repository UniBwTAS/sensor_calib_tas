/*
 * Copyright (c) 2026, Perception for Autonomous Driving Lab,
 * Institute for Autonomous Driving, Universität der Bundeswehr München
 * All rights reserved.
 *
 * Author: Bianca Forkel
 *
 * This file is part of the sensor_calib_tas package.
 * Licensed under the BSD 3-Clause License.
 * See the LICENSE file in the project root for full license information.
 */

#include <cmath>

#include <GeographicLib/UTMUPS.hpp>
#include <Eigen/Geometry>

#include "navsat_to_ins_frame.h"

namespace
{
struct UtmPoint
{
    double x{0.0};
    double y{0.0};
    double z{0.0};
    int zone{-1};
    bool north_hemisphere{true};
};

/// Project a geographic fix to UTM. Pass setzone to force a zone (so the INS and
/// all antennas share one projection); use UTMUPS::STANDARD to auto-select.
bool toUtm(const NavSatToInsFrame::GnssFix& fix, int setzone, UtmPoint& utm) noexcept
{
    if (!std::isfinite(fix.latitude) || !std::isfinite(fix.longitude) || !std::isfinite(fix.altitude))
        return false;

    try
    {
        GeographicLib::UTMUPS::Forward(
            fix.latitude, fix.longitude, utm.zone, utm.north_hemisphere, utm.x, utm.y, setzone);
    }
    catch (const std::exception&)
    {
        return false;
    }

    utm.z = fix.altitude;
    return true;
}
} // namespace

void NavSatToInsFrame::setAntennaIds(const std::vector<ReceiverID>& ids) noexcept
{
    antenna_ids_ = ids;
}

void NavSatToInsFrame::setSensorOrientation(double qx, double qy, double qz, double qw) noexcept
{
    sensor_orientation_ = Quaternion{qx, qy, qz, qw};
}

void NavSatToInsFrame::setAntennaFix(ReceiverID id, const GnssFix& fix) noexcept
{
    antenna_fixes_[id] = fix;
}

bool NavSatToInsFrame::ready() const noexcept
{
    return sensor_fix_.has_value() && sensor_orientation_.has_value() && !antenna_ids_.empty();
}

std::vector<NavSatToInsFrame::RelativePoint> NavSatToInsFrame::computeRelativePoints() const noexcept
{
    std::vector<RelativePoint> points;

    if (!ready())
        return points;

    UtmPoint ins_utm;
    if (!toUtm(*sensor_fix_, GeographicLib::UTMUPS::STANDARD, ins_utm))
        return points;

    Eigen::Quaterniond q_ins_in_utm(
        sensor_orientation_->w, sensor_orientation_->x, sensor_orientation_->y, sensor_orientation_->z);
    if (q_ins_in_utm.squaredNorm() <= 1e-12)
        return points;
    q_ins_in_utm.normalize();
    const Eigen::Matrix3d rotation_utm_in_ins = q_ins_in_utm.toRotationMatrix().transpose();

    points.reserve(antenna_fixes_.size());
    for (const auto& [antenna_id, fix] : antenna_fixes_)
    {
        UtmPoint ant_utm;
        // Force the INS zone so antenna and INS always share a single projection.
        if (!toUtm(fix, ins_utm.zone, ant_utm))
            continue;

        const Eigen::Vector3d rel_utm(ant_utm.x - ins_utm.x, ant_utm.y - ins_utm.y, ant_utm.z - ins_utm.z);
        const Eigen::Vector3d rel_ins = rotation_utm_in_ins * rel_utm;

        points.push_back(RelativePoint{antenna_id, rel_ins.x(), rel_ins.y(), rel_ins.z()});
    }

    return points;
}
