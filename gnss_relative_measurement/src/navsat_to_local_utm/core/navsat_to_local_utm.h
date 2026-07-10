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

#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <vector>

using ReceiverID = std::int16_t;

struct GnssFix
{
    double latitude{0.0};
    double longitude{0.0};
    double altitude{0.0};
};

struct LocalPoint
{
    ReceiverID id{0};
    double x{0.0};
    double y{0.0};
    double z{0.0};
};

struct UtmPoint
{
    double x{0.0};
    double y{0.0};
    double z{0.0};
    int zone{-1};
    bool north_hemisphere{true};
};

class NavSatToLocalUtm
{
  public:
    std::vector<LocalPoint> computeLocalPoints() noexcept;

    std::vector<ReceiverID> gnss_ids_;
    std::map<ReceiverID, GnssFix> gnss_fixes_;
    std::optional<UtmPoint> origin_;
    std::optional<GnssFix> origin_fix_;
    double geoid_height_{0.0};
};
