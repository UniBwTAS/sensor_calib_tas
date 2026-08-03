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

import { ExtensionContext } from "@foxglove/extension";

import { initExtrinsicSensorCalibPanel } from "./ExtrinsicSensorCalibPanel";

export function activate(extensionContext: ExtensionContext): void {
  extensionContext.registerPanel({
    name: "Extrinsic Sensor Calib (TAS)",
    initPanel: initExtrinsicSensorCalibPanel,
  });
}
