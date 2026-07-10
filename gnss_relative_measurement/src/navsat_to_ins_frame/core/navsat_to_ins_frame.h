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

/**
 * ROS-agnostic core of the relative GNSS measurement node.
 *
 * Converts the INS fix and the board-mounted antenna fixes to UTM (via
 * GeographicLib), then expresses every antenna position relative to the INS in
 * the INS body frame using the INS orientation. The INS UTM zone is forced for
 * all antennas so they share a single projection.
 */
class NavSatToInsFrame
{
  public:
    using ReceiverID = std::int16_t;

    struct GnssFix
    {
        double latitude{0.0};
        double longitude{0.0};
        double altitude{0.0};
    };

    struct RelativePoint
    {
        ReceiverID id{0};
        double x{0.0};
        double y{0.0};
        double z{0.0};
    };

    /// Configure which board-mounted antennas exist (by receiver id).
    void setAntennaIds(const std::vector<ReceiverID>& ids) noexcept;
    const std::vector<ReceiverID>& antennaIds() const noexcept
    {
        return antenna_ids_;
    }
    bool hasAntennas() const noexcept
    {
        return !antenna_ids_.empty();
    }

    /// Feed the latest inputs.
    void setSensorFix(const GnssFix& fix) noexcept
    {
        sensor_fix_ = fix;
    }
    void setSensorOrientation(double qx, double qy, double qz, double qw) noexcept;
    void setAntennaFix(ReceiverID id, const GnssFix& fix) noexcept;

    /// True once an INS fix, an INS orientation and at least one antenna exist.
    bool ready() const noexcept;

    /**
     * Antenna positions relative to the INS, expressed in the INS frame. Only
     * antennas with a received fix are included. Returns empty if inputs are
     * missing or the INS fix/orientation cannot be processed.
     */
    std::vector<RelativePoint> computeRelativePoints() const noexcept;

  private:
    struct Quaternion
    {
        double x{0.0};
        double y{0.0};
        double z{0.0};
        double w{1.0};
    };

    std::vector<ReceiverID> antenna_ids_;
    std::map<ReceiverID, GnssFix> antenna_fixes_;
    std::optional<GnssFix> sensor_fix_;
    std::optional<Quaternion> sensor_orientation_;
};
