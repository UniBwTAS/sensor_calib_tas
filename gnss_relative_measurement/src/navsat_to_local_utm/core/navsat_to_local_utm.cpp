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

#include "navsat_to_local_utm.h"

static bool toUtm(const GnssFix& fix, int setzone, UtmPoint& utm) noexcept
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
std::vector<LocalPoint> NavSatToLocalUtm::computeLocalPoints() noexcept
{
    std::vector<LocalPoint> points;

    if (gnss_fixes_.empty() || gnss_ids_.empty())
        return points;

    if (!origin_)
    {
        UtmPoint origin;
        bool projected = false;
        for (const auto& [gnss_id, fix] : gnss_fixes_)
        {
            if (toUtm(fix, GeographicLib::UTMUPS::STANDARD, origin))
            {
                origin.z -= geoid_height_;
                origin_fix_ = fix;
                projected = true;
                break;
            }
        }
        if (!projected)
            return points;
        origin_ = origin;
    }

    points.reserve(gnss_fixes_.size());
    for (const auto& [gnss_id, fix] : gnss_fixes_)
    {
        UtmPoint utm_point;
        if (!toUtm(fix, origin_->zone, utm_point))
            continue;
        utm_point.z -= geoid_height_;

        points.push_back(
            LocalPoint{gnss_id, utm_point.x - origin_->x, utm_point.y - origin_->y, utm_point.z - origin_->z});
    }

    return points;
}
