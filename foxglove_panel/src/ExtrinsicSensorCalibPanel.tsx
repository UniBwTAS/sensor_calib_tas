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

import {
  Accordion,
  AccordionDetails,
  AccordionSummary,
  Alert,
  Button,
  Checkbox,
  Divider,
  Radio,
  FormControlLabel,
  Menu,
  MenuItem,
  Paper,
  Switch,
  Tab,
  Table,
  TableBody,
  TableCell,
  TableContainer,
  TableHead,
  TableRow,
  TableSortLabel,
  Tabs,
  TextField,
  Typography,
} from "@mui/material";
import ExpandMoreIcon from "@mui/icons-material/ExpandMore";
import KeyboardArrowRightIcon from "@mui/icons-material/KeyboardArrowRight";
import { useCallback, useEffect, useLayoutEffect, useMemo, useRef, useState } from "react";
import { createRoot } from "react-dom/client";

import { MessageDefinition } from "@foxglove/message-definition";
import { PanelExtensionContext, Subscription } from "@foxglove/extension";
import Stack from "./Stack";
import ThemeProvider from "./ThemeProvider";

import {
  IntrinsicsCameraState,
  IntrinsicsTab,
  intrinsicsPublishDatatypes,
  intrinsicsRequestSchemas,
  parseAutoMeasureActive,
  parseIntrinsicsStates,
} from "./IntrinsicsTab";

const TOPICS = {
  status: "/sensor_calib/extrinsic_sensor_calib/status",
  residuals: "/sensor_calib/extrinsic_sensor_calib/residuals",
  overallResiduals: "/sensor_calib/extrinsic_sensor_calib/overall_residuals",
  boardPoses: "/sensor_calib/extrinsic_sensor_calib/board_poses",
  sensorPoses: "/sensor_calib/extrinsic_sensor_calib/sensor_poses",
  detectionStatus: "/sensor_calib/extrinsic_sensor_calib/detection_status",
  measurementIndices: "/sensor_calib/extrinsic_sensor_calib/measurement_indices",
  requestMeasure: "/sensor_calib/extrinsic_sensor_calib/requests/measure",
  requestRemoveLastMeasurement: "/sensor_calib/extrinsic_sensor_calib/requests/remove_last_measurement",
  requestSolve: "/sensor_calib/extrinsic_sensor_calib/requests/solve",
  requestVerify: "/sensor_calib/extrinsic_sensor_calib/requests/verify",
  requestResetSensorPose: "/sensor_calib/extrinsic_sensor_calib/requests/reset_sensor_pose",
  requestResetBoardPose: "/sensor_calib/extrinsic_sensor_calib/requests/reset_board_pose",
  requestPreview: "/sensor_calib/extrinsic_sensor_calib/requests/preview",
  requestSaveToFile: "/sensor_calib/extrinsic_sensor_calib/requests/save_to_file",
  requestLoadFromFile: "/sensor_calib/extrinsic_sensor_calib/requests/load_from_file",
  requestMeasurementsToUse: "/sensor_calib/extrinsic_sensor_calib/requests/measurements_to_use",
  requestSensorPosesToOptimize: "/sensor_calib/extrinsic_sensor_calib/requests/sensor_poses_to_optimize",
  requestMeasurementIdxToVisualize:
    "/sensor_calib/extrinsic_sensor_calib/requests/measurement_idx_to_visualize",
  intrinsics: "/sensor_calib/extrinsic_sensor_calib/intrinsics",
  requestIntrinsicsToOptimize: "/sensor_calib/extrinsic_sensor_calib/requests/intrinsics_to_optimize",
  requestResetIntrinsics: "/sensor_calib/extrinsic_sensor_calib/requests/reset_intrinsics",
  requestComputeUncertainties: "/sensor_calib/extrinsic_sensor_calib/requests/compute_uncertainties",
  requestWriteCameraInfoYaml: "/sensor_calib/extrinsic_sensor_calib/requests/write_camera_info_yaml",
  requestAutoMeasure: "/sensor_calib/extrinsic_sensor_calib/requests/auto_measure",
  utmOrigin: "/sensor_calib/absolute_gnss_measurement/origin",
} as const;

const INTRINSICS_TOPICS = {
  intrinsicsToOptimize: TOPICS.requestIntrinsicsToOptimize,
  resetIntrinsics: TOPICS.requestResetIntrinsics,
  computeUncertainties: TOPICS.requestComputeUncertainties,
  writeCameraInfoYaml: TOPICS.requestWriteCameraInfoYaml,
  autoMeasure: TOPICS.requestAutoMeasure,
} as const;

const READ_TOPICS = [
  TOPICS.status,
  TOPICS.utmOrigin,
  TOPICS.residuals,
  TOPICS.overallResiduals,
  TOPICS.boardPoses,
  TOPICS.sensorPoses,
  TOPICS.detectionStatus,
  TOPICS.measurementIndices,
  TOPICS.intrinsics,
] as const;

const NO_CONNECTION_MESSAGE = "No connection to extrinsic_sensor_calib node!";
const CONNECTED_NO_STATUS_MESSAGE = "Connected (waiting for status text)";

const BOOLEAN_PARAMETERS = [
  "use_optimized_sensor_pose_for_board_init",
  "set_all_board_poses_constant",
  "set_all_sensor_poses_constant",
  "show_camera_image_in_debug_image",
  "show_error_lines",
  "show_pred_corner_points",
  "show_measured_corner_points",
  "show_all_measurements",
] as const;

// Detector parameters exposed per hole_pattern_detector_<lidar> node, grouped for the
// panel. Type matters on send: int params must not receive floats.
type DetectorField = { name: string; type: "double" | "int" | "bool" };

const DETECTOR_FIELD_GROUPS: { title: string; fields: DetectorField[] }[] = [
  {
    title: "Crop box",
    fields: [
      { name: "min_x", type: "double" },
      { name: "max_x", type: "double" },
      { name: "min_y", type: "double" },
      { name: "max_y", type: "double" },
      { name: "min_z", type: "double" },
      { name: "max_z", type: "double" },
      { name: "crop_in_base_link", type: "bool" },
      { name: "auto_crop_from_gnss", type: "bool" },
      { name: "auto_crop_window_xy", type: "double" },
      { name: "auto_crop_window_z", type: "double" },
    ],
  },
  {
    title: "Plane segmentation",
    fields: [
      { name: "max_num_input_points", type: "int" },
      { name: "plane_distance_threshold", type: "double" },
      { name: "max_angle_to_upright", type: "int" },
    ],
  },
  {
    title: "Board detection",
    fields: [
      { name: "cluster_tolerance", type: "double" },
      { name: "min_num_points_on_board", type: "int" },
      { name: "max_num_points_on_board", type: "int" },
      { name: "depth_tolerance", type: "double" },
      { name: "width_tolerance", type: "double" },
      { name: "height_tolerance", type: "double" },
      { name: "normal_tolerance", type: "int" },
    ],
  },
];

// The plain crop bounds; shared across all lidars when every detector crops in base_link
// (the box then describes one physical volume in vehicle coordinates).
const CROP_BOUND_FIELDS: DetectorField[] = DETECTOR_FIELD_GROUPS[0]!.fields.filter(
  (field) => field.type !== "bool",
);
const CROP_BOUND_NAMES = new Set(CROP_BOUND_FIELDS.map((field) => field.name));
// Manual box fields; irrelevant while auto-crop overrides the box (center +/- window, base_link forced).
const MANUAL_CROP_FIELD_NAMES = new Set(
  DETECTOR_FIELD_GROUPS[0]!.fields.filter((field) => !field.name.startsWith("auto_crop")).map((field) => field.name),
);

// Per-detector status text: /sensor_calib/hole_pattern_detector_<lidar>/detection_status
const LIDAR_STATUS_TOPIC_RE = /hole_pattern_detector_([^/]+)\/detection_status$/;
function lidarStatusTopic(lidar: string): string {
  return `/sensor_calib/hole_pattern_detector_${lidar}/detection_status`;
}

const DETECTOR_FIELDS: DetectorField[] = DETECTOR_FIELD_GROUPS.flatMap((group) => group.fields);
const DETECTOR_FIELD_NAMES = new Set(DETECTOR_FIELDS.map((field) => field.name));

type BooleanParameterName = (typeof BOOLEAN_PARAMETERS)[number];
type BooleanParameterValues = Record<BooleanParameterName, boolean | undefined>;

type ResidualGroup = {
  group: string;
  name: string;
  unit: string;
  rmse: number;
  min_residual: number;
  max_residual: number;
  count: number;
};

type PoseRow = {
  from: string;
  to: string;
  translation: { x: number; y: number; z: number };
  rotation: { x: number; y: number; z: number; w: number };
};

function parsePoseSigmas(message: unknown): Record<string, number[]> {
  const uncertainties = asObject(message)?.["uncertainties"];
  if (!Array.isArray(uncertainties)) {
    return {};
  }
  const sigmas: Record<string, number[]> = {};
  for (const entry of uncertainties) {
    const uncertainty = asObject(entry);
    const child = asString(uncertainty?.["child_frame_id"]);
    const sigma = uncertainty?.["sigma"];
    const sigmaValues = Array.isArray(sigma)
      ? sigma.map((value) => Number(value))
      : ArrayBuffer.isView(sigma)
        ? Array.from(sigma as unknown as ArrayLike<number>, (value) => Number(value))
        : [];
    if (child && sigmaValues.some((value) => value > 0)) {
      sigmas[child] = sigmaValues;
    }
  }
  return sigmas;
}

type DetectionRow = { sensor: string; detections: number; ageSec: number };
type MeasurementRow = { measurement_idx: number; measurement_id: number };
type SortDirection = "asc" | "desc";
type ResidualSortField = "group" | "name" | "unit" | "rmse" | "min_residual" | "max_residual" | "count";
type ResidualSortState = { field: ResidualSortField; direction: SortDirection };

type Props = { context: PanelExtensionContext };

function asObject(value: unknown): Record<string, unknown> | undefined {
  return value != undefined && typeof value === "object" ? (value as Record<string, unknown>) : undefined;
}
function asString(value: unknown): string {
  return typeof value === "string" ? value : "";
}
function asNumber(value: unknown): number {
  const parsed = Number(value);
  return Number.isFinite(parsed) ? parsed : 0;
}
function normalizeTopic(topic: string): string {
  return topic.startsWith("/") ? topic.slice(1) : topic;
}
function topicMatches(actualTopic: string, expectedTopic: string): boolean {
  return normalizeTopic(actualTopic) === normalizeTopic(expectedTopic);
}
function buildReadSubscriptions(): Subscription[] {
  const topicNames = new Set<string>();
  for (const topic of READ_TOPICS) {
    const n = normalizeTopic(topic);
    topicNames.add(n);
    topicNames.add(`/${n}`);
  }
  return Array.from(topicNames, (topic) => ({ topic, preload: true }));
}
function labeledValueWithSigma(
  label: string,
  value: number,
  sigma: number | undefined,
  digits: number,
  sigmaDigits: number,
): JSX.Element {
  return (
    <Stack key={label}>
      <span>{`${label}: ${formatValue(value, digits)}`}</span>
      {sigma != undefined && sigma > 0 && (
        <Typography variant="caption" color="text.secondary">
          ±{formatValue(sigma, sigmaDigits)}
        </Typography>
      )}
    </Stack>
  );
}

function formatValue(value: number, digits: number): string {
  return value.toFixed(digits);
}
function residualKey(group: ResidualGroup): string {
  return `${group.group}::${group.name}`;
}

function parseResidualGroups(message: unknown): ResidualGroup[] {
  const groups = asObject(message)?.["residual_groups"];
  if (!Array.isArray(groups)) {
    return [];
  }
  return groups.map((entry) => {
    const g = asObject(entry);
    return {
      group: asString(g?.["group"]),
      name: asString(g?.["name"]),
      unit: asString(g?.["unit"]),
      rmse: asNumber(g?.["rmse"]),
      min_residual: asNumber(g?.["min_residual"]),
      max_residual: asNumber(g?.["max_residual"]),
      count: asNumber(g?.["count"]),
    };
  });
}

function parsePoseRows(message: unknown, key = "poses"): PoseRow[] {
  const poses = asObject(message)?.[key];
  if (!Array.isArray(poses)) {
    return [];
  }
  return poses.map((entry) => {
    const pose = asObject(entry);
    const header = asObject(pose?.["header"]);
    const transform = asObject(pose?.["transform"]);
    const translation = asObject(transform?.["translation"]);
    const rotation = asObject(transform?.["rotation"]);
    return {
      from: asString(header?.["frame_id"]),
      to: asString(pose?.["child_frame_id"]),
      translation: {
        x: asNumber(translation?.["x"]),
        y: asNumber(translation?.["y"]),
        z: asNumber(translation?.["z"]),
      },
      rotation: {
        x: asNumber(rotation?.["x"]),
        y: asNumber(rotation?.["y"]),
        z: asNumber(rotation?.["z"]),
        w: asNumber(rotation?.["w"]),
      },
    };
  });
}

function parseDetectionRows(message: unknown, fallbackNowSec: number): DetectionRow[] {
  const root = asObject(message);
  const rows = root?.["detection_stati"];
  if (!Array.isArray(rows)) {
    return [];
  }
  // Outer header.stamp = sim-time-now from the calibration node (same time
  // domain as the inner per-sensor stamps).
  // foxglove-bridge nutzt `nsec`, native rclpy `nanosec` — beide probieren.
  const stampNs = (stamp: ReturnType<typeof asObject>): number =>
    asNumber(stamp?.["nanosec"]) || asNumber(stamp?.["nsec"]);
  const outerHeader = asObject(root?.["header"]);
  const outerStamp = asObject(outerHeader?.["stamp"]);
  const outerSec = asNumber(outerStamp?.["sec"]);
  const outerNs = stampNs(outerStamp);
  const nowSec = outerSec > 0 ? outerSec + outerNs * 1e-9 : fallbackNowSec;
  return rows.map((entry) => {
    const status = asObject(entry);
    const header = asObject(status?.["header"]);
    const stamp = asObject(header?.["stamp"]);
    const sec = asNumber(stamp?.["sec"]);
    const nanosec = stampNs(stamp);
    return {
      sensor: asString(header?.["frame_id"]),
      detections: asNumber(status?.["num_detections"]),
      ageSec: Math.max(0, nowSec - (sec + nanosec * 1e-9)),
    };
  });
}

function parseMeasurementRows(message: unknown): MeasurementRow[] {
  const rows = asObject(message)?.["measurement_indices"];
  if (!Array.isArray(rows)) {
    return [];
  }
  return rows.map((entry) => {
    const r = asObject(entry);
    return {
      measurement_idx: asNumber(r?.["measurement_idx"]),
      measurement_id: asNumber(r?.["measurement_id"]),
    };
  });
}

function parseParameterValue(value: unknown): boolean | undefined {
  if (typeof value === "boolean") {
    return value;
  }
  const object = asObject(value);
  if (!object) {
    return undefined;
  }
  if (typeof object["bool_value"] === "boolean") {
    return object["bool_value"] as boolean;
  }
  if (typeof object["value"] === "boolean") {
    return object["value"] as boolean;
  }
  return undefined;
}

function compareValues(left: string | number, right: string | number): number {
  if (typeof left === "string" && typeof right === "string") {
    return left.localeCompare(right);
  }
  return Number(left) - Number(right);
}

function sortResidualGroups(rows: readonly ResidualGroup[], sortState: ResidualSortState): ResidualGroup[] {
  const sorted = [...rows];
  sorted.sort((left, right) => {
    const direction = sortState.direction === "asc" ? 1 : -1;
    return direction * compareValues(left[sortState.field], right[sortState.field]);
  });
  return sorted;
}

function quaternionToEulerDegrees(rotation: { x: number; y: number; z: number; w: number }): {
  roll: number;
  pitch: number;
  yaw: number;
} {
  const { x, y, z, w } = rotation;
  const roll = Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y));
  const pitchTerm = Math.max(-1, Math.min(1, 2 * (w * y - z * x)));
  const pitch = Math.asin(pitchTerm);
  const yaw = Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
  const toDegrees = 180 / Math.PI;
  return { roll: roll * toDegrees, pitch: pitch * toDegrees, yaw: yaw * toDegrees };
}

function quaternionToEulerRadians(rotation: { x: number; y: number; z: number; w: number }): {
  roll: number;
  pitch: number;
  yaw: number;
} {
  const degrees = quaternionToEulerDegrees(rotation);
  const toRadians = Math.PI / 180;
  return {
    roll: degrees.roll * toRadians,
    pitch: degrees.pitch * toRadians,
    yaw: degrees.yaw * toRadians,
  };
}

function quatMultiply(
  a: { x: number; y: number; z: number; w: number },
  b: { x: number; y: number; z: number; w: number },
): { x: number; y: number; z: number; w: number } {
  return {
    w: a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
    x: a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
    y: a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
    z: a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
  };
}

function quatRotate(
  q: { x: number; y: number; z: number; w: number },
  v: { x: number; y: number; z: number },
): { x: number; y: number; z: number } {
  const r = quatMultiply(quatMultiply(q, { x: v.x, y: v.y, z: v.z, w: 0 }), {
    x: -q.x,
    y: -q.y,
    z: -q.z,
    w: q.w,
  });
  return { x: r.x, y: r.y, z: r.z };
}

function poseToUtm(refFromUtm: PoseRow, refFromSensor: PoseRow, utmFrame: string): PoseRow {
  const qInv = { x: -refFromUtm.rotation.x, y: -refFromUtm.rotation.y, z: -refFromUtm.rotation.z, w: refFromUtm.rotation.w };
  const d = {
    x: refFromSensor.translation.x - refFromUtm.translation.x,
    y: refFromSensor.translation.y - refFromUtm.translation.y,
    z: refFromSensor.translation.z - refFromUtm.translation.z,
  };
  return {
    from: utmFrame,
    to: refFromSensor.to,
    translation: quatRotate(qInv, d),
    rotation: quatMultiply(qInv, refFromSensor.rotation),
  };
}

function utmToGeographic(
  easting: number,
  northing: number,
  zone: number,
  northHemisphere: boolean,
): { latitude: number; longitude: number; convergence: number } {
  const a = 6378137.0;
  const f = 1.0 / 298.257223563;
  const e = Math.sqrt(f * (2.0 - f));
  const rad2deg = 180.0 / Math.PI;
  if (zone === 0) {
    const x = easting - 2000000.0;
    const y = northing - 2000000.0;
    const rho = Math.hypot(x, y);
    const t = (rho * Math.sqrt(Math.pow(1.0 + e, 1.0 + e) * Math.pow(1.0 - e, 1.0 - e))) / (2.0 * a * 0.994);
    let phi = Math.PI / 2.0 - 2.0 * Math.atan(t);
    for (let iteration = 0; iteration < 20; iteration++) {
      const phiNew =
        Math.PI / 2.0 -
        2.0 * Math.atan(t * Math.pow((1.0 - e * Math.sin(phi)) / (1.0 + e * Math.sin(phi)), e / 2.0));
      const converged = Math.abs(phiNew - phi) < 1e-15;
      phi = phiNew;
      if (converged) {
        break;
      }
    }
    const longitude = rho > 0.0 ? Math.atan2(x, northHemisphere ? -y : y) * rad2deg : 0.0;
    return {
      latitude: northHemisphere ? phi * rad2deg : -phi * rad2deg,
      longitude,
      convergence: northHemisphere ? longitude : -longitude,
    };
  }
  const k0 = 0.9996;
  const n = f / (2.0 - f);
  const n2 = n * n;
  const n3 = n2 * n;
  const n4 = n3 * n;
  const n5 = n4 * n;
  const n6 = n5 * n;
  const rectifyingRadius = (a / (1.0 + n)) * (1.0 + n2 / 4.0 + n4 / 64.0 + n6 / 256.0);
  const beta = [
    n / 2.0 - (2.0 / 3.0) * n2 + (37.0 / 96.0) * n3 - n4 / 360.0 - (81.0 / 512.0) * n5 + (96199.0 / 604800.0) * n6,
    n2 / 48.0 + n3 / 15.0 - (437.0 / 1440.0) * n4 + (46.0 / 105.0) * n5 - (1118711.0 / 3870720.0) * n6,
    (17.0 / 480.0) * n3 - (37.0 / 840.0) * n4 - (209.0 / 4480.0) * n5 + (5569.0 / 90720.0) * n6,
    (4397.0 / 161280.0) * n4 - (11.0 / 504.0) * n5 - (830251.0 / 7257600.0) * n6,
    (4583.0 / 161280.0) * n5 - (108847.0 / 3991680.0) * n6,
    (20648693.0 / 638668800.0) * n6,
  ];
  const xi = (northing - (northHemisphere ? 0.0 : 10000000.0)) / (k0 * rectifyingRadius);
  const eta = (easting - 500000.0) / (k0 * rectifyingRadius);
  let xiP = xi;
  let etaP = eta;
  let pP = 1.0;
  let qP = 0.0;
  beta.forEach((b, index) => {
    const j = index + 1;
    xiP -= b * Math.sin(2 * j * xi) * Math.cosh(2 * j * eta);
    etaP -= b * Math.cos(2 * j * xi) * Math.sinh(2 * j * eta);
    pP -= 2 * j * b * Math.cos(2 * j * xi) * Math.cosh(2 * j * eta);
    qP += 2 * j * b * Math.sin(2 * j * xi) * Math.sinh(2 * j * eta);
  });
  const sinhEtaP = Math.sinh(etaP);
  const cosXiP = Math.cos(xiP);
  const tauP = Math.sin(xiP) / Math.sqrt(sinhEtaP * sinhEtaP + cosXiP * cosXiP);
  let tau = tauP;
  for (let iteration = 0; iteration < 20; iteration++) {
    const sigma = Math.sinh(e * Math.atanh((e * tau) / Math.sqrt(1.0 + tau * tau)));
    const tauI = tau * Math.sqrt(1.0 + sigma * sigma) - sigma * Math.sqrt(1.0 + tau * tau);
    const dTau =
      (((tauP - tauI) / Math.sqrt(1.0 + tauI * tauI)) * (1.0 + (1.0 - e * e) * tau * tau)) /
      ((1.0 - e * e) * Math.sqrt(1.0 + tau * tau));
    tau += dTau;
    if (Math.abs(dTau) < 1e-14) {
      break;
    }
  }
  const longitude = (zone - 1) * 6.0 - 177.0 + Math.atan2(sinhEtaP, cosXiP) * rad2deg;
  return {
    latitude: Math.atan(tau) * rad2deg,
    longitude: ((((longitude + 180.0) % 360.0) + 360.0) % 360.0) - 180.0,
    convergence: (Math.atan(Math.tan(xiP) * Math.tanh(etaP)) + Math.atan2(qP, pP)) * rad2deg,
  };
}

type GeographicPoseRow = PoseRow & { latitude: number; longitude: number; altitude: number };

function poseToGeographic(
  utmPose: PoseRow,
  origin: { easting: number; northing: number; altitude: number; zone: number; northHemisphere: boolean },
): GeographicPoseRow {
  const geographic = utmToGeographic(
    origin.easting + utmPose.translation.x,
    origin.northing + utmPose.translation.y,
    origin.zone,
    origin.northHemisphere,
  );
  const halfYaw = (-geographic.convergence * Math.PI) / 360.0;
  return {
    ...utmPose,
    rotation: quatMultiply({ x: 0, y: 0, z: Math.sin(halfYaw), w: Math.cos(halfYaw) }, utmPose.rotation),
    latitude: geographic.latitude,
    longitude: geographic.longitude,
    altitude: origin.altitude + utmPose.translation.z,
  };
}

function inversePose(pose: PoseRow): PoseRow {
  const { x, y, z, w } = pose.rotation;
  const norm = x * x + y * y + z * z + w * w;
  const invQ = {
    x: -x / norm,
    y: -y / norm,
    z: -z / norm,
    w: w / norm,
  };
  const tx = pose.translation.x;
  const ty = pose.translation.y;
  const tz = pose.translation.z;
  const qx = invQ.x;
  const qy = invQ.y;
  const qz = invQ.z;
  const qw = invQ.w;

  const vx = tx;
  const vy = ty;
  const vz = tz;
  const uvx = qy * vz - qz * vy;
  const uvy = qz * vx - qx * vz;
  const uvz = qx * vy - qy * vx;
  const uuvx = qy * uvz - qz * uvy;
  const uuvy = qz * uvx - qx * uvz;
  const uuvz = qx * uvy - qy * uvx;
  const rx = vx + 2 * (qw * uvx + uuvx);
  const ry = vy + 2 * (qw * uvy + uuvy);
  const rz = vz + 2 * (qw * uvz + uuvz);

  return {
    from: pose.from,
    to: pose.to,
    translation: { x: -rx, y: -ry, z: -rz },
    rotation: invQ,
  };
}

const REQUEST_SCHEMAS: [string, string][] = [
  [TOPICS.requestMeasure, "std_msgs/msg/Bool"],
  [TOPICS.requestRemoveLastMeasurement, "std_msgs/msg/Empty"],
  [TOPICS.requestSolve, "std_msgs/msg/Empty"],
  [TOPICS.requestVerify, "std_msgs/msg/Empty"],
  [TOPICS.requestResetSensorPose, "sensor_calib_msgs/msg/Reset"],
  [TOPICS.requestResetBoardPose, "sensor_calib_msgs/msg/Reset"],
  [TOPICS.requestPreview, "std_msgs/msg/Bool"],
  [TOPICS.requestSaveToFile, "std_msgs/msg/String"],
  [TOPICS.requestLoadFromFile, "std_msgs/msg/String"],
  [TOPICS.requestMeasurementsToUse, "sensor_calib_msgs/msg/UseResiduals"],
  [TOPICS.requestSensorPosesToOptimize, "sensor_calib_msgs/msg/OptimizeSensorPoses"],
  [TOPICS.requestMeasurementIdxToVisualize, "sensor_calib_msgs/msg/MeasurementIndex"],
  ...intrinsicsRequestSchemas(INTRINSICS_TOPICS),
];

const publishDatatypes = new Map<string, MessageDefinition>([
  ["std_msgs/msg/Empty", { name: "std_msgs/msg/Empty", definitions: [] }],
  ["std_msgs/Empty", { name: "std_msgs/msg/Empty", definitions: [] }],
  [
    "std_msgs/msg/String",
    { name: "std_msgs/msg/String", definitions: [{ type: "string", name: "data", isArray: false, isComplex: false }] },
  ],
  [
    "std_msgs/String",
    { name: "std_msgs/msg/String", definitions: [{ type: "string", name: "data", isArray: false, isComplex: false }] },
  ],
  [
    "std_msgs/msg/Bool",
    { name: "std_msgs/msg/Bool", definitions: [{ type: "bool", name: "data", isArray: false, isComplex: false }] },
  ],
  [
    "std_msgs/Bool",
    { name: "std_msgs/msg/Bool", definitions: [{ type: "bool", name: "data", isArray: false, isComplex: false }] },
  ],
  [
    "builtin_interfaces/msg/Time",
    {
      name: "builtin_interfaces/msg/Time",
      definitions: [
        { type: "int32", name: "sec", isArray: false, isComplex: false },
        { type: "uint32", name: "nanosec", isArray: false, isComplex: false },
      ],
    },
  ],
  [
    "builtin_interfaces/Time",
    {
      name: "builtin_interfaces/msg/Time",
      definitions: [
        { type: "int32", name: "sec", isArray: false, isComplex: false },
        { type: "uint32", name: "nanosec", isArray: false, isComplex: false },
      ],
    },
  ],
  [
    "std_msgs/msg/Header",
    {
      name: "std_msgs/msg/Header",
      definitions: [
        { type: "builtin_interfaces/Time", name: "stamp", isArray: false, isComplex: true },
        { type: "string", name: "frame_id", isArray: false, isComplex: false },
      ],
    },
  ],
  [
    "std_msgs/Header",
    {
      name: "std_msgs/msg/Header",
      definitions: [
        { type: "builtin_interfaces/Time", name: "stamp", isArray: false, isComplex: true },
        { type: "string", name: "frame_id", isArray: false, isComplex: false },
      ],
    },
  ],
]);

publishDatatypes.set("sensor_calib_msgs/msg/UseResidual", {
  name: "sensor_calib_msgs/msg/UseResidual",
  definitions: [
    { type: "string", name: "group", isArray: false, isComplex: false },
    { type: "string", name: "name", isArray: false, isComplex: false },
    { type: "bool", name: "use", isArray: false, isComplex: false },
  ],
});
publishDatatypes.set("sensor_calib_msgs/UseResidual", publishDatatypes.get("sensor_calib_msgs/msg/UseResidual")!);
publishDatatypes.set("sensor_calib_msgs/msg/UseResiduals", {
  name: "sensor_calib_msgs/msg/UseResiduals",
  definitions: [
    { type: "std_msgs/Header", name: "header", isArray: false, isComplex: true },
    { type: "sensor_calib_msgs/UseResidual", name: "use_residuals", isArray: true, isComplex: true },
  ],
});
publishDatatypes.set("sensor_calib_msgs/UseResiduals", publishDatatypes.get("sensor_calib_msgs/msg/UseResiduals")!);
publishDatatypes.set("sensor_calib_msgs/msg/OptimizeSensorPose", {
  name: "sensor_calib_msgs/msg/OptimizeSensorPose",
  definitions: [
    { type: "string", name: "from_frame", isArray: false, isComplex: false },
    { type: "string", name: "to_frame", isArray: false, isComplex: false },
    { type: "bool", name: "optimize_translation_x", isArray: false, isComplex: false },
    { type: "bool", name: "optimize_translation_y", isArray: false, isComplex: false },
    { type: "bool", name: "optimize_translation_z", isArray: false, isComplex: false },
    { type: "bool", name: "optimize_rotation", isArray: false, isComplex: false },
  ],
});
publishDatatypes.set("sensor_calib_msgs/OptimizeSensorPose", publishDatatypes.get("sensor_calib_msgs/msg/OptimizeSensorPose")!);
publishDatatypes.set("sensor_calib_msgs/msg/OptimizeSensorPoses", {
  name: "sensor_calib_msgs/msg/OptimizeSensorPoses",
  definitions: [
    { type: "std_msgs/Header", name: "header", isArray: false, isComplex: true },
    { type: "sensor_calib_msgs/OptimizeSensorPose", name: "optimize_sensor_poses", isArray: true, isComplex: true },
  ],
});
publishDatatypes.set("sensor_calib_msgs/OptimizeSensorPoses", publishDatatypes.get("sensor_calib_msgs/msg/OptimizeSensorPoses")!);
publishDatatypes.set("sensor_calib_msgs/msg/MeasurementIndex", {
  name: "sensor_calib_msgs/msg/MeasurementIndex",
  definitions: [
    { type: "int32", name: "measurement_idx", isArray: false, isComplex: false },
    { type: "int32", name: "measurement_id", isArray: false, isComplex: false },
  ],
});
publishDatatypes.set("sensor_calib_msgs/MeasurementIndex", publishDatatypes.get("sensor_calib_msgs/msg/MeasurementIndex")!);
publishDatatypes.set("sensor_calib_msgs/msg/Reset", {
  name: "sensor_calib_msgs/msg/Reset",
  definitions: [
    { type: "std_msgs/Header", name: "header", isArray: false, isComplex: true },
    { type: "string", name: "from_frame_id", isArray: false, isComplex: false },
    { type: "string", name: "to_frame_id", isArray: false, isComplex: false },
    { type: "uint8", name: "mode", isArray: false, isComplex: false },
    { type: "bool", name: "reset_translation_x", isArray: false, isComplex: false },
    { type: "bool", name: "reset_translation_y", isArray: false, isComplex: false },
    { type: "bool", name: "reset_translation_z", isArray: false, isComplex: false },
    { type: "bool", name: "reset_rotation", isArray: false, isComplex: false },
  ],
});
publishDatatypes.set("sensor_calib_msgs/Reset", publishDatatypes.get("sensor_calib_msgs/msg/Reset")!);
for (const [name, definition] of intrinsicsPublishDatatypes) {
  publishDatatypes.set(name, definition);
  publishDatatypes.set(name.replace("/msg/", "/"), definition);
}

const ros1Header = {
  name: "std_msgs/msg/Header",
  definitions: [
    { type: "uint32", name: "seq", isArray: false, isComplex: false },
    { type: "builtin_interfaces/Time", name: "stamp", isArray: false, isComplex: true },
    { type: "string", name: "frame_id", isArray: false, isComplex: false },
  ],
};
const publishDatatypesRos1 = new Map(publishDatatypes);
publishDatatypesRos1.set("std_msgs/msg/Header", ros1Header);
publishDatatypesRos1.set("std_msgs/Header", ros1Header);

export default function ExtrinsicSensorCalibPanel({ context }: Props): React.JSX.Element {
  const [colorScheme, setColorScheme] = useState<"dark" | "light">("light");
  const [renderDone, setRenderDone] = useState<() => void>(() => () => {});
  const [tabIndex, setTabIndex] = useState(0);

  const [statusText, setStatusText] = useState(NO_CONNECTION_MESSAGE);
  const statusTextRef = useRef(NO_CONNECTION_MESSAGE);
  const [, setHasConnection] = useState(false);
  const lastStatusUpdateMsRef = useRef<number>(0);

  const [requestError, setRequestError] = useState<string | undefined>();
  const [parameterError, setParameterError] = useState<string | undefined>();

  const [residuals, setResiduals] = useState<ResidualGroup[]>([]);
  const [overallResiduals, setOverallResiduals] = useState<ResidualGroup[]>([]);
  const [sensorPosesOriginal, setSensorPosesOriginal] = useState<PoseRow[]>([]);
  const [sensorPosesVehicle, setSensorPosesVehicle] = useState<PoseRow[]>([]);
  const [boardPoses, setBoardPoses] = useState<PoseRow[]>([]);
  const [utmOrigin, setUtmOrigin] = useState<
    | {
        frameId: string;
        easting: number;
        northing: number;
        altitude: number;
        zone: number;
        northHemisphere: boolean;
        latitude: number;
        longitude: number;
      }
    | undefined
  >(undefined);
  const [detectionRows, setDetectionRows] = useState<DetectionRow[]>([]);
  const [measurementRows, setMeasurementRows] = useState<MeasurementRow[]>([]);
  const [intrinsicsStates, setIntrinsicsStates] = useState<IntrinsicsCameraState[]>([]);
  const [autoMeasureActive, setAutoMeasureActive] = useState(false);
  const [sensorPoseSigmas, setSensorPoseSigmas] = useState<Record<string, number[]>>({});

  const [residualEnabledMap, setResidualEnabledMap] = useState<Record<string, boolean>>({});
  const [sensorOptimizeMask, setSensorOptimizeMask] = useState<Record<string, number>>({});
  const [boardOptimizeMap, setBoardOptimizeMap] = useState<Record<string, boolean>>({});

  const [overallResidualSort, setOverallResidualSort] = useState<ResidualSortState>({ field: "name", direction: "asc" });
  const [residualSort, setResidualSort] = useState<ResidualSortState>({ field: "name", direction: "asc" });

  const [previewEnabled, setPreviewEnabled] = useState(false);
  const [filePath, setFilePath] = useState("/tmp/extrinsic_sensor_calib.bin");
  const [selectedMeasurement, setSelectedMeasurement] = useState("latest");
  const [sensorMenuAnchor, setSensorMenuAnchor] = useState<{ x: number; y: number } | null>(null);
  useEffect(() => {
    if (utmViewDefaultApplied.current || !utmOrigin) {
      return;
    }
    const anchored = sensorPosesOriginal.some((p) => p.from === utmOrigin.frameId);
    if (anchored) {
      utmViewDefaultApplied.current = true;
      setShowVehicleCoordinates(false);
    }
  }, [utmOrigin, sensorPosesOriginal]);

  const [sensorSubmenu, setSensorSubmenu] = useState<{ kind: "show" | "copy" | "reset"; anchor: HTMLElement } | null>(null);
  const [boardMenuAnchor, setBoardMenuAnchor] = useState<{ x: number; y: number } | null>(null);
  const [selectedSensorPose, setSelectedSensorPose] = useState<PoseRow | undefined>();
  const [selectedBoardPose, setSelectedBoardPose] = useState<PoseRow | undefined>();
  const [showVehicleCoordinates, setShowVehicleCoordinates] = useState(true);
  const [showUtmCoordinates, setShowUtmCoordinates] = useState(false);
  const [showGeographicCoordinates, setShowGeographicCoordinates] = useState(false);
  const [copyUseQuaternions, setCopyUseQuaternions] = useState(true);
  const [copyUseDegrees, setCopyUseDegrees] = useState(true);
  const [copyUseVehicleCoordinates, setCopyUseVehicleCoordinates] = useState(false);
  const [copyUseUtmCoordinates, setCopyUseUtmCoordinates] = useState(false);
  const [copyUseGeographicCoordinates, setCopyUseGeographicCoordinates] = useState(false);
  const utmViewDefaultApplied = useRef(false);
  const [copyUseInversePose, setCopyUseInversePose] = useState(false);
  const [resetOnlySelectedComponents, setResetOnlySelectedComponents] = useState(false);

  const [parameterValues, setParameterValues] = useState<BooleanParameterValues>({
    use_optimized_sensor_pose_for_board_init: undefined,
    set_all_board_poses_constant: undefined,
    set_all_sensor_poses_constant: undefined,
    show_camera_image_in_debug_image: undefined,
    show_error_lines: undefined,
    show_pred_corner_points: undefined,
    show_measured_corner_points: undefined,
    show_all_measurements: undefined,
  });

  const [maxMeasurementAgeSec, setMaxMeasurementAgeSec] = useState<number>(2);

  // lidar (hole_pattern_detector_<lidar>) -> { min_x, max_x, ... } crop-box values,
  // discovered dynamically from the node parameters.
  const [cropValues, setCropValues] = useState<Record<string, Record<string, number | boolean>>>({});
  // in-progress text edits (keyed "<lidar>.<field>"), so the read-back below does not clobber typing.
  const [cropDrafts, setCropDrafts] = useState<Record<string, string>>({});
  // lidar -> latest ~/detection_status text from the detector node.
  const [lidarStatuses, setLidarStatuses] = useState<Record<string, string>>({});
  const subscribedLidarsRef = useRef<string>("");

  // A ROS 1 bridge resolves "pkg/Type", a ROS 2 bridge "pkg/msg/Type"; the profile is
  // unknown until a data source is connected, so re-advertise whenever it changed.
  const advertisedProfileRef = useRef<string | undefined>("unset");
  const advertiseRequests = useCallback(() => {
    const profile = detectedProfileRef.current ?? context.dataSourceProfile;
    if (advertisedProfileRef.current === profile) {
      return;
    }
    advertisedProfileRef.current = profile;
    for (const [topic, schema] of REQUEST_SCHEMAS) {
      try {
        context.unadvertise?.(topic);
      } catch {
      }
      try {
        context.advertise?.(topic, profile === "ros1" ? schema.replace("/msg/", "/") : schema, {
          datatypes: profile === "ros1" ? publishDatatypesRos1 : publishDatatypes,
        });
      } catch {
      }
    }
  }, [context]);

  const publishRequest = useCallback(
    (topic: string, message: unknown) => {
      if (!context.publish) {
        setRequestError("Connect to a data source that supports publishing.");
        return;
      }
      try {
        advertiseRequests();
        context.publish(topic, message);
        setRequestError(undefined);
      } catch (error: unknown) {
        setRequestError(error instanceof Error ? error.message : String(error));
      }
    },
    [context, advertiseRequests],
  );

  const utmSensorPoses = useMemo(() => {
    if (!utmOrigin) {
      return undefined;
    }
    const refFromUtm = sensorPosesOriginal.find((p) => p.to === utmOrigin.frameId);
    if (!refFromUtm) {
      return undefined;
    }
    return sensorPosesOriginal.map((p) => poseToUtm(refFromUtm, p, utmOrigin.frameId));
  }, [sensorPosesOriginal, utmOrigin]);

  const geographicSensorPoses = useMemo(() => {
    if (!utmOrigin) {
      return undefined;
    }
    const utmPoses = utmSensorPoses ?? sensorPosesOriginal.filter((p) => p.from === utmOrigin.frameId);
    if (utmPoses.length === 0) {
      return undefined;
    }
    return utmPoses.map((p) => poseToGeographic(p, utmOrigin));
  }, [sensorPosesOriginal, utmOrigin, utmSensorPoses]);

  const geographicPoseByTo = useMemo(() => {
    const map: Record<string, GeographicPoseRow> = {};
    for (const p of geographicSensorPoses ?? []) {
      map[p.to] = p;
    }
    return map;
  }, [geographicSensorPoses]);

  const displayedSensorPoses = useMemo(() => {
    if (!showVehicleCoordinates && showGeographicCoordinates && geographicSensorPoses) {
      return geographicSensorPoses;
    }
    if (!showVehicleCoordinates && showUtmCoordinates && utmSensorPoses) {
      return utmSensorPoses;
    }
    if (showVehicleCoordinates && sensorPosesVehicle.length === sensorPosesOriginal.length) {
      return sensorPosesVehicle;
    }
    return sensorPosesOriginal;
  }, [sensorPosesOriginal, sensorPosesVehicle, showVehicleCoordinates, showUtmCoordinates, utmSensorPoses, showGeographicCoordinates, geographicSensorPoses]);

  const originalPoseByKey = useMemo(() => {
    const map: Record<string, PoseRow> = {};
    for (const pose of sensorPosesOriginal) {
      map[`${pose.from}::${pose.to}`] = pose;
    }
    return map;
  }, [sensorPosesOriginal]);

  const vehiclePoseByKey = useMemo(() => {
    const map: Record<string, PoseRow> = {};
    for (const pose of sensorPosesVehicle) {
      map[`${pose.from}::${pose.to}`] = pose;
    }
    return map;
  }, [sensorPosesVehicle]);

  useEffect(() => {
    let lastTickMs = Date.now();
    const intervalId = setInterval(() => {
      const nowMs = Date.now();
      const tickDelayMs = nowMs - lastTickMs;
      lastTickMs = nowMs;
      if (tickDelayMs > 1000) {
        return;
      }
      const connected = Date.now() - lastStatusUpdateMsRef.current <= 5000;
      setHasConnection((previous) => (previous === connected ? previous : connected));
      const busy = ["Loading", "Saving", "Computing uncertainties", "Solving"].some((prefix) =>
        statusTextRef.current.startsWith(prefix),
      );
      if (!connected && !busy) {
        setStatusText(NO_CONNECTION_MESSAGE);
      }
    }, 200);
    return () => clearInterval(intervalId);
  }, []);

  // context.dataSourceProfile is a mount-time snapshot (empty when the panel mounts
  // before the connection), so derive the live profile from the advertised topic
  // schemas instead: "pkg/msg/Type" = ROS 2, "pkg/Type" = ROS 1.
  const detectedProfileRef = useRef<string | undefined>(undefined);

  // ROS 2: node parameters, keyed "<fully-qualified-node>.<param>" — the bridge splits
  // on the FIRST '.'; '/'-separated or bare keys spawn phantom parameter clients.
  // ROS 1: the nodes use dynamic_reconfigure, which ignores raw parameter-server
  // writes, so call the node's set_parameters reconfigure service instead.
  const applyParameters = useCallback(
    (node: string, changes: { name: string; value: number | boolean; kind: "bool" | "int" | "double" }[]) => {
      if (changes.length === 0) {
        return;
      }
      if ((detectedProfileRef.current ?? context.dataSourceProfile) === "ros1") {
        if (!context.callService) {
          setParameterError("Data source does not support service calls.");
          return;
        }
        const config = {
          bools: changes.filter((c) => c.kind === "bool").map((c) => ({ name: c.name, value: Boolean(c.value) })),
          ints: changes.filter((c) => c.kind === "int").map((c) => ({ name: c.name, value: Math.round(Number(c.value)) })),
          strs: [],
          doubles: changes.filter((c) => c.kind === "double").map((c) => ({ name: c.name, value: Number(c.value) })),
          groups: [],
        };
        context.callService(`${node}/set_parameters`, { config }).catch((error: unknown) => {
          setParameterError(error instanceof Error ? error.message : String(error));
        });
        return;
      }
      for (const change of changes) {
        context.setParameter(
          `${node}.${change.name}`,
          change.kind === "bool"
            ? Boolean(change.value)
            : change.kind === "int"
              ? Math.round(Number(change.value))
              : Number(change.value),
        );
      }
    },
    [context],
  );

  const setBooleanParameter = useCallback(
    (name: BooleanParameterName, value: boolean) => {
      try {
        applyParameters("/sensor_calib/extrinsic_sensor_calib", [{ name, value, kind: "bool" }]);
        setParameterValues((previous) => ({ ...previous, [name]: value }));
        setParameterError(undefined);
      } catch (error: unknown) {
        setParameterError(error instanceof Error ? error.message : String(error));
      }
    },
    [applyParameters],
  );

  // One shared crop box for all lidars once every detector crops in base_link.
  const sharedCropMode = useMemo(() => {
    const lidars = Object.keys(cropValues);
    return lidars.length > 0 && lidars.every((lidar) => cropValues[lidar]?.crop_in_base_link === true);
  }, [cropValues]);

  const sharedCropMismatch = useMemo(() => {
    if (!sharedCropMode) {
      return false;
    }
    const lidars = Object.keys(cropValues);
    return CROP_BOUND_FIELDS.some((field) =>
      lidars.some((lidar) => cropValues[lidar]?.[field.name] !== cropValues[lidars[0]!]?.[field.name]),
    );
  }, [sharedCropMode, cropValues]);

  // Draft-aware: the window fields follow the checkbox before Send is pressed.
  const autoCropActive = (lidar: string): boolean =>
    (cropDrafts[`${lidar}.auto_crop_from_gnss`] ?? String(cropValues[lidar]?.auto_crop_from_gnss ?? false)) === "true";
  const anyAutoCropActive = Object.keys(cropValues).some(autoCropActive);
  const allAutoCropActive = Object.keys(cropValues).length > 0 && Object.keys(cropValues).every(autoCropActive);

  const sendCrops = useCallback(() => {
    try {
      for (const [lidar, fields] of Object.entries(cropValues)) {
        const changes: { name: string; value: number | boolean; kind: "bool" | "int" | "double" }[] = [];
        for (const field of DETECTOR_FIELDS) {
          const useShared = sharedCropMode && CROP_BOUND_NAMES.has(field.name);
          const draft = cropDrafts[`${useShared ? "shared" : lidar}.${field.name}`];
          if (field.type === "bool") {
            const value = draft != undefined ? draft === "true" : fields[field.name];
            if (typeof value === "boolean") {
              changes.push({ name: field.name, value, kind: "bool" });
            }
            continue;
          }
          const raw = draft != undefined && draft !== "" ? Number(draft) : fields[field.name];
          if (typeof raw === "number" && !Number.isNaN(raw)) {
            changes.push({ name: field.name, value: raw, kind: field.type });
          }
        }
        applyParameters(`/sensor_calib/hole_pattern_detector_${lidar}`, changes);
      }
      setParameterError(undefined);
    } catch (error: unknown) {
      setParameterError(error instanceof Error ? error.message : String(error));
    }
  }, [applyParameters, cropValues, cropDrafts, sharedCropMode]);

  const receiveCrops = useCallback(() => {
    const drafts: Record<string, string> = {};
    const firstLidar = Object.keys(cropValues).sort()[0];
    for (const [lidar, fields] of Object.entries(cropValues)) {
      for (const field of DETECTOR_FIELDS) {
        const v = fields[field.name];
        if (v != undefined) {
          drafts[`${lidar}.${field.name}`] = String(v);
          if (sharedCropMode && lidar === firstLidar && CROP_BOUND_NAMES.has(field.name)) {
            drafts[`shared.${field.name}`] = String(v);
          }
        }
      }
    }
    setCropDrafts(drafts);
  }, [cropValues, sharedCropMode]);

  const pushMeasurementSelection = useCallback(
    (value: string) => {
      if (value === "latest") {
        publishRequest(TOPICS.requestMeasurementIdxToVisualize, { measurement_idx: -1, measurement_id: -1 });
        return;
      }
      const [idx, id] = value.split(":").map((v) => Number(v));
      publishRequest(TOPICS.requestMeasurementIdxToVisualize, {
        measurement_idx: Number.isFinite(idx) ? idx : -1,
        measurement_id: Number.isFinite(id) ? id : -1,
      });
    },
    [publishRequest],
  );

  const updateOptimizeMessage = useCallback(
    (nextMaskMap: Record<string, number>) => {
      publishRequest(TOPICS.requestSensorPosesToOptimize, {
        optimize_sensor_poses: displayedSensorPoses.map((pose) => {
          const key = `${pose.from}::${pose.to}`;
          const mask = nextMaskMap[key] ?? 15;
          return {
            from_frame: pose.from,
            to_frame: pose.to,
            optimize_translation_x: (mask & 1) !== 0,
            optimize_translation_y: (mask & 2) !== 0,
            optimize_translation_z: (mask & 4) !== 0,
            optimize_rotation: (mask & 8) !== 0,
          };
        }),
      });
    },
    [displayedSensorPoses, publishRequest],
  );

  const updateBoardOptimizeMessage = useCallback(
    (nextBoardMap: Record<string, boolean>) => {
      publishRequest(TOPICS.requestSensorPosesToOptimize, {
        optimize_sensor_poses: boardPoses.map((pose) => {
          const key = `${pose.from}::${pose.to}`;
          const optimize = nextBoardMap[key] ?? true;
          return {
            from_frame: pose.from,
            to_frame: pose.to,
            optimize_translation_x: optimize,
            optimize_translation_y: optimize,
            optimize_translation_z: optimize,
            optimize_rotation: optimize,
          };
        }),
      });
    },
    [publishRequest, boardPoses],
  );

  useLayoutEffect(() => {
    context.subscribe(buildReadSubscriptions());
    context.setDefaultPanelTitle("Extrinsic Sensor Calib");
    context.watch("currentFrame");
    context.watch("currentTime");
    context.watch("parameters");
    context.watch("colorScheme");
    context.watch("topics");

    context.onRender = (renderState, done) => {
      setRenderDone(() => done);
      if (renderState.colorScheme) {
        setColorScheme(renderState.colorScheme);
      }

      if (renderState.topics) {
        const schema = renderState.topics.find((topic) => topic.schemaName?.includes("/"))?.schemaName;
        if (schema != undefined) {
          detectedProfileRef.current = schema.includes("/msg/") ? "ros2" : "ros1";
          advertiseRequests();
        }
      }

      if (renderState.parameters) {
        setParameterValues((previous) => {
          const next = { ...previous };
          for (const name of BOOLEAN_PARAMETERS) {
            const candidates = [
              renderState.parameters?.get(name),
              renderState.parameters?.get(`/sensor_calib/extrinsic_sensor_calib/${name}`),
              renderState.parameters?.get(`/sensor_calib/extrinsic_sensor_calib.${name}`),
              renderState.parameters?.get(`sensor_calib.extrinsic_sensor_calib.${name}`),
            ];
            for (const c of candidates) {
              const parsed = parseParameterValue(c);
              if (parsed != undefined) {
                next[name] = parsed;
                break;
              }
            }
          }
          return next;
        });

        const ageCandidates = [
          renderState.parameters.get("max_measurement_age"),
          renderState.parameters.get("/sensor_calib/extrinsic_sensor_calib/max_measurement_age"),
          renderState.parameters.get("/sensor_calib/extrinsic_sensor_calib.max_measurement_age"),
          renderState.parameters.get("sensor_calib.extrinsic_sensor_calib.max_measurement_age"),
        ];
        for (const candidate of ageCandidates) {
          if (typeof candidate === "number" && candidate > 0) {
            setMaxMeasurementAgeSec(candidate);
            break;
          }
        }

        const crops: Record<string, Record<string, number | boolean>> = {};
        for (const [key, value] of renderState.parameters) {
          const match = key.match(/hole_pattern_detector_([^./]+)[./]([a-z0-9_]+)$/);
          const lidar = match?.[1];
          const field = match?.[2];
          if (
            lidar != undefined &&
            field != undefined &&
            DETECTOR_FIELD_NAMES.has(field) &&
            (typeof value === "number" || typeof value === "boolean")
          ) {
            (crops[lidar] ??= {})[field] = value;
          }
        }
        if (Object.keys(crops).length > 0) {
          setCropValues((previous) =>
            JSON.stringify(previous) === JSON.stringify(crops) ? previous : crops,
          );
          // Subscribe the per-detector status topics once the lidars are known.
          const lidarsKey = Object.keys(crops).sort().join(",");
          if (lidarsKey !== subscribedLidarsRef.current) {
            subscribedLidarsRef.current = lidarsKey;
            context.subscribe([
              ...buildReadSubscriptions(),
              ...Object.keys(crops).map((lidar) => ({ topic: lidarStatusTopic(lidar), preload: true })),
            ]);
          }
        }
      }

      if (renderState.currentFrame && renderState.currentFrame.length > 0) {
        let gotAny = false;
        for (const event of renderState.currentFrame) {
          if (topicMatches(event.topic, TOPICS.status)) {
            setStatusText(asString(asObject(event.message)?.["data"]));
            gotAny = true;
            continue;
          }
          if (topicMatches(event.topic, TOPICS.residuals)) {
            setResiduals(parseResidualGroups(event.message));
            gotAny = true;
            continue;
          }
          if (topicMatches(event.topic, TOPICS.overallResiduals)) {
            setOverallResiduals(parseResidualGroups(event.message));
            gotAny = true;
            continue;
          }
          if (topicMatches(event.topic, TOPICS.sensorPoses)) {
            const root = asObject(event.message);
            const posesVehicle = parsePoseRows(root, "poses_in_vehicle_coordinate_system");
            const posesOriginal = parsePoseRows(root, "poses");
            setSensorPosesOriginal(posesOriginal);
            setSensorPosesVehicle(posesVehicle);
            setSensorPoseSigmas(parsePoseSigmas(root));
            gotAny = true;
            continue;
          }
          if (topicMatches(event.topic, TOPICS.boardPoses)) {
            setBoardPoses(parsePoseRows(event.message));
            gotAny = true;
            continue;
          }
          if (topicMatches(event.topic, TOPICS.utmOrigin)) {
            const root = asObject(event.message);
            const header = asObject(root?.["header"]);
            setUtmOrigin({
              frameId: asString(header?.["frame_id"]),
              easting: asNumber(root?.["easting"]),
              northing: asNumber(root?.["northing"]),
              altitude: asNumber(root?.["altitude"]),
              zone: asNumber(root?.["zone"]),
              northHemisphere: Boolean(root?.["north_hemisphere"]),
              latitude: asNumber(root?.["latitude"]),
              longitude: asNumber(root?.["longitude"]),
            });
            gotAny = true;
            continue;
          }
          if (topicMatches(event.topic, TOPICS.detectionStatus)) {
            // Sim time vom Playback (renderState.currentTime), Fallback wall clock.
            const ct = renderState.currentTime;
            const nowSec = ct ? ct.sec + ct.nsec * 1e-9 : Date.now() / 1000;
            setDetectionRows(parseDetectionRows(event.message, nowSec));
            gotAny = true;
            continue;
          }
          if (topicMatches(event.topic, TOPICS.measurementIndices)) {
            setMeasurementRows(parseMeasurementRows(event.message));
            gotAny = true;
            continue;
          }
          if (topicMatches(event.topic, TOPICS.intrinsics)) {
            setIntrinsicsStates(parseIntrinsicsStates(event.message));
            setAutoMeasureActive(parseAutoMeasureActive(event.message));
            gotAny = true;
            continue;
          }
          const lidarMatch = LIDAR_STATUS_TOPIC_RE.exec(event.topic);
          if (lidarMatch) {
            const lidar = lidarMatch[1]!;
            const text = asString(asObject(event.message)?.["data"]);
            setLidarStatuses((previous) =>
              previous[lidar] === text ? previous : { ...previous, [lidar]: text },
            );
            gotAny = true;
          }
        }

        if (gotAny) {
          setHasConnection(true);
          lastStatusUpdateMsRef.current = Date.now();
          if (statusTextRef.current === NO_CONNECTION_MESSAGE) {
            setStatusText(CONNECTED_NO_STATUS_MESSAGE);
          }
        }
      }
    };

    advertiseRequests();

    // No resource-freeing cleanup here. The PanelExtensionAdapter mounts the
    // panel twice on initial load (player INITIALIZING -> PRESENT); the first
    // instance's React unmount runs asynchronously, AFTER the second instance's
    // setup. A cleanup that unsubscribes / unadvertises / clears onRender would
    // tear down what the live instance just set up: incoming messages (and
    // renderState.parameters) never render and the request topics' publisher
    // count drops to 0, so the panel stays "offline" until manually re-added.
    // deps are [context] -> this effect never re-runs at runtime, so dropping the
    // cleanup leaks nothing; the adapter clears subscriptions/publishers on real
    // unmount itself.
  }, [context, advertiseRequests]);

  useEffect(() => {
    statusTextRef.current = statusText;
  }, [statusText]);

  useEffect(() => {
    renderDone();
  }, [renderDone]);

  const sortedResiduals = useMemo(() => sortResidualGroups(residuals, residualSort), [residuals, residualSort]);
  const sortedOverallResiduals = useMemo(
    () => sortResidualGroups(overallResiduals, overallResidualSort),
    [overallResiduals, overallResidualSort],
  );

  const sendMeasure = useCallback((amend: boolean) => publishRequest(TOPICS.requestMeasure, { data: !amend }), [publishRequest]);
  const sendRemoveLast = useCallback(() => publishRequest(TOPICS.requestRemoveLastMeasurement, {}), [publishRequest]);
  const sendSolve = useCallback(() => publishRequest(TOPICS.requestSolve, {}), [publishRequest]);
  const sendVerify = useCallback(() => publishRequest(TOPICS.requestVerify, {}), [publishRequest]);
  const sendReset = useCallback(() => {
    const resetAll = {
      from_frame_id: "",
      to_frame_id: "",
      mode: 0,
      reset_translation_x: true,
      reset_translation_y: true,
      reset_translation_z: true,
      reset_rotation: true,
    };
    publishRequest(TOPICS.requestResetSensorPose, resetAll);
    publishRequest(TOPICS.requestResetBoardPose, resetAll);
  }, [publishRequest]);
  const writeClipboard = useCallback((text: string) => {
    const fallback = () => {
      const textarea = document.createElement("textarea");
      textarea.value = text;
      textarea.style.position = "fixed";
      textarea.style.opacity = "0";
      document.body.appendChild(textarea);
      textarea.select();
      let ok = false;
      try {
        ok = document.execCommand("copy");
      } finally {
        textarea.remove();
      }
      if (!ok) {
        setRequestError("Clipboard access is not available in this environment.");
      }
    };
    if (navigator.clipboard?.writeText) {
      void navigator.clipboard.writeText(text).catch(() => {
        fallback();
      });
      return;
    }
    fallback();
  }, []);

  const publishResetSensorPose = useCallback(
    (mode: number) => {
      if (!selectedSensorPose) {
        return;
      }
      const key = `${selectedSensorPose.from}::${selectedSensorPose.to}`;
      const mask = sensorOptimizeMask[key] ?? 15;
      publishRequest(TOPICS.requestResetSensorPose, {
        from_frame_id: selectedSensorPose.from,
        to_frame_id: selectedSensorPose.to,
        mode,
        reset_translation_x: resetOnlySelectedComponents ? (mask & 1) !== 0 : true,
        reset_translation_y: resetOnlySelectedComponents ? (mask & 2) !== 0 : true,
        reset_translation_z: resetOnlySelectedComponents ? (mask & 4) !== 0 : true,
        reset_rotation: resetOnlySelectedComponents ? (mask & 8) !== 0 : true,
      });
    },
    [publishRequest, resetOnlySelectedComponents, selectedSensorPose, sensorOptimizeMask],
  );

  const setResidualSortField = (field: ResidualSortField, overall: boolean) => {
    const setter = overall ? setOverallResidualSort : setResidualSort;
    setter((previous) =>
      previous.field === field
        ? { field, direction: previous.direction === "asc" ? "desc" : "asc" }
        : { field, direction: "asc" },
    );
  };

  const renderResidualTable = (rows: ResidualGroup[], sort: ResidualSortState, overall: boolean) => (
    <TableContainer sx={{ maxHeight: "100%" }}>
      <Table stickyHeader size="small">
        <TableHead>
          <TableRow>
            {[
              ["group", "Sensor"],
              ["name", "Board"],
              ["unit", "Unit"],
              ["rmse", "RMSE"],
              ["min_residual", "Min."],
              ["max_residual", "Max."],
              ["count", "Count"],
            ].map(([field, label]) => (
              <TableCell key={field}>
                <TableSortLabel
                  active={sort.field === field}
                  direction={sort.field === field ? sort.direction : "asc"}
                  onClick={() => setResidualSortField(field as ResidualSortField, overall)}
                >
                  {label}
                </TableSortLabel>
              </TableCell>
            ))}
            {!overall && <TableCell>Use</TableCell>}
          </TableRow>
        </TableHead>
        <TableBody>
          {rows.map((row) => {
            const key = residualKey(row);
            return (
              <TableRow key={key} hover>
                <TableCell>{row.group}</TableCell>
                <TableCell>{row.name}</TableCell>
                <TableCell>{row.unit}</TableCell>
                <TableCell>{formatValue(row.rmse, 3)}</TableCell>
                <TableCell>{formatValue(row.min_residual, 3)}</TableCell>
                <TableCell>{formatValue(row.max_residual, 3)}</TableCell>
                <TableCell>{row.count}</TableCell>
                {!overall && (
                  <TableCell padding="checkbox">
                    <Checkbox
                      checked={residualEnabledMap[key] ?? true}
                      onChange={() => {
                        setResidualEnabledMap((previous) => {
                          const next = { ...previous, [key]: !(previous[key] ?? true) };
                          publishRequest(TOPICS.requestMeasurementsToUse, {
                            header: { stamp: { sec: 0, nanosec: 0 }, frame_id: "" },
                            use_residuals: residuals.map((r) => ({
                              group: r.group,
                              name: r.name,
                              use: next[residualKey(r)] ?? true,
                            })),
                          });
                          return next;
                        });
                      }}
                    />
                  </TableCell>
                )}
              </TableRow>
            );
          })}
        </TableBody>
      </Table>
    </TableContainer>
  );

  return (
    <ThemeProvider isDark={colorScheme === "dark"}>
      <Stack fullHeight gap={1} padding={1.5} overflow="hidden">
        <Paper variant="outlined" sx={{ p: 1 }}>
          <Typography variant="subtitle2">Status</Typography>
          <Typography variant="body2" whiteSpace="pre-wrap">{statusText}</Typography>
        </Paper>

        {(requestError || parameterError) && (
          <Stack gap={1}>
            {requestError && <Alert severity="error">{requestError}</Alert>}
            {parameterError && <Alert severity="error">{parameterError}</Alert>}
          </Stack>
        )}

        <Paper variant="outlined" sx={{ display: "flex", flexDirection: "column", minHeight: 0, flex: 1 }}>
          <Tabs value={tabIndex} onChange={(_e, value: number) => setTabIndex(value)} variant="scrollable" scrollButtons="auto">
            <Tab label="Verification" title="Verify calibration results (or your initial calibration) for every sensor based on min/max/RMSE of the measurement residuals" />
            <Tab label="Measurements" title="Show if the target is currently detected by the individual sensors" />
            <Tab label="Residuals" title="Show all measurement residuals used in the optimization problem; uncheck “Use” to exclude a measurement from the optimization problem" />
            <Tab label="Sensor Poses" title="Show current calibration results (or your initial calibration); update them by pressing “Solve”; copy or reset a sensor pose via right click; set a sensor pose constant by unchecking “Optimize”" />
            <Tab label="Board Poses" title="Show current board poses; update them by pressing “Verify”; reset a board pose (to its initial detection) via right click; set a board pose constant by unchecking “Optimize”" />
            <Tab label="Intrinsics" title="Show current camera intrinsics (or your initial calibration); update them by pressing “Solve”; copy or reset intrinsics via right click; set K or D constant by unchecking “Optimize”; capture handheld board snapshots with auto-capture" />
          </Tabs>
          <Stack flex={1} style={{ minHeight: 0 }}>
            {tabIndex === 0 && renderResidualTable(sortedOverallResiduals, overallResidualSort, true)}
            {tabIndex === 1 && (
              <Stack flex={1} padding={1} gap={1} overflow="auto">
                <Stack direction="row" alignItems="baseline" gap={1}>
                  <Typography variant="body2" color="text.secondary">Live detection status</Typography>
                  <Typography
                    variant="caption"
                    color={detectionRows.length === 0 ? "text.secondary" : "success.main"}
                  >
                    {detectionRows.length === 0
                      ? "No detection status received"
                      : `${detectionRows.length} sensor${detectionRows.length === 1 ? "" : "s"} reporting`}
                  </Typography>
                </Stack>
                <TableContainer>
                  <Table size="small" stickyHeader>
                    <TableHead><TableRow><TableCell>Sensor</TableCell><TableCell>Num. Detections</TableCell><TableCell>Age (in s)</TableCell></TableRow></TableHead>
                    <TableBody>
                      {detectionRows.map((row) => (
                        <TableRow key={row.sensor} hover>
                          <TableCell>{row.sensor}</TableCell>
                          <TableCell sx={{ backgroundColor: row.detections > 0 ? "#00FF00" : "#FF0000", color: "#000000" }}>{row.detections}</TableCell>
                          <TableCell sx={{ backgroundColor: row.ageSec < maxMeasurementAgeSec ? "#00FF00" : "#FF0000", color: "#000000" }}>{formatValue(row.ageSec, 2)}</TableCell>
                        </TableRow>
                      ))}
                    </TableBody>
                  </Table>
                </TableContainer>
                <TextField
                  select
                  SelectProps={{ native: true }}
                  label="Visualize recorded measurement"
                  value={selectedMeasurement}
                  onChange={(event) => {
                    const value = event.target.value;
                    setSelectedMeasurement(value);
                    pushMeasurementSelection(value);
                  }}
                  size="small"
                >
                  <option value="latest">latest</option>
                  {measurementRows.map((row) => {
                    const value = `${row.measurement_idx}:${row.measurement_id}`;
                    return <option key={value} value={value}>{`${row.measurement_idx} - ${row.measurement_id}`}</option>;
                  })}
                </TextField>
              </Stack>
            )}
            {tabIndex === 2 && renderResidualTable(sortedResiduals, residualSort, false)}
            {tabIndex === 3 && (
              <TableContainer sx={{ maxHeight: "100%" }}>
                <Table stickyHeader size="small">
                  <TableHead>
                    <TableRow>
                      <TableCell rowSpan={2}>from</TableCell><TableCell rowSpan={2}>to</TableCell><TableCell rowSpan={2}>Translation (in m)</TableCell><TableCell rowSpan={2}>Euler rotation (in deg.)</TableCell><TableCell rowSpan={2}>Distance (in m)</TableCell>
                      <TableCell align="center" colSpan={4}>Optimize</TableCell>
                    </TableRow>
                    <TableRow>
                      <TableCell align="center" sx={{ width: 44, minWidth: 44, maxWidth: 44 }}>x</TableCell><TableCell align="center" sx={{ width: 44, minWidth: 44, maxWidth: 44 }}>y</TableCell><TableCell align="center" sx={{ width: 44, minWidth: 44, maxWidth: 44 }}>z</TableCell><TableCell align="center" sx={{ width: 44, minWidth: 44, maxWidth: 44 }}>R</TableCell>
                    </TableRow>
                  </TableHead>
                  <TableBody>
                    {displayedSensorPoses.map((row, index) => {
                      const key = `${row.from}::${row.to}`;
                      const mask = sensorOptimizeMask[key] ?? 15;
                      const euler = quaternionToEulerDegrees(row.rotation);
                      const geographic = showGeographicCoordinates && !showVehicleCoordinates ? geographicPoseByTo[row.to] : undefined;
                      const distance = Math.sqrt(row.translation.x ** 2 + row.translation.y ** 2 + row.translation.z ** 2);
                      const toggle = (bit: number) => {
                        setSensorOptimizeMask((previous) => {
                          const nextMask = (previous[key] ?? 15) ^ bit;
                          const next = { ...previous, [key]: nextMask };
                          updateOptimizeMessage(next);
                          return next;
                        });
                      };
                      return (
                        <TableRow
                          key={`${key}-${index}`}
                          hover
                          onContextMenu={(event) => {
                            event.preventDefault();
                            setSelectedSensorPose(row);
                            setSensorMenuAnchor({ x: event.clientX + 2, y: event.clientY - 6 });
                          }}
                        >
                          <TableCell>{utmOrigin && !showVehicleCoordinates && row.from === utmOrigin.frameId ? (geographic ? "wgs84" : "utm") : row.from}</TableCell><TableCell>{row.to}</TableCell>
                          <TableCell>
                            {geographic ? (
                              <Stack direction="row" gap={1}>
                                {labeledValueWithSigma("lat", geographic.latitude, undefined, 8, 3)}
                                {labeledValueWithSigma("lon", geographic.longitude, undefined, 8, 3)}
                                {labeledValueWithSigma("alt", geographic.altitude, undefined, 3, 3)}
                              </Stack>
                            ) : utmOrigin && !showVehicleCoordinates && row.from === utmOrigin.frameId ? (
                              <Stack direction="row" gap={1}>
                                {labeledValueWithSigma("E", utmOrigin.easting + row.translation.x, showUtmCoordinates ? undefined : sensorPoseSigmas[row.to]?.[0], 3, 3)}
                                {labeledValueWithSigma("N", utmOrigin.northing + row.translation.y, showUtmCoordinates ? undefined : sensorPoseSigmas[row.to]?.[1], 3, 3)}
                                {labeledValueWithSigma("alt", utmOrigin.altitude + row.translation.z, showUtmCoordinates ? undefined : sensorPoseSigmas[row.to]?.[2], 3, 3)}
                              </Stack>
                            ) : (
                              <Stack direction="row" gap={1}>
                                {labeledValueWithSigma("x", row.translation.x, sensorPoseSigmas[row.to]?.[0], 3, 3)}
                                {labeledValueWithSigma("y", row.translation.y, sensorPoseSigmas[row.to]?.[1], 3, 3)}
                                {labeledValueWithSigma("z", row.translation.z, sensorPoseSigmas[row.to]?.[2], 3, 3)}
                              </Stack>
                            )}
                          </TableCell>
                          <TableCell>
                            <Stack direction="row" gap={1}>
                              {labeledValueWithSigma("r", euler.roll, !showUtmCoordinates && !showGeographicCoordinates && sensorPoseSigmas[row.to] ? (sensorPoseSigmas[row.to]![3]! * 180) / Math.PI : undefined, 3, 3)}
                              {labeledValueWithSigma("p", euler.pitch, !showUtmCoordinates && !showGeographicCoordinates && sensorPoseSigmas[row.to] ? (sensorPoseSigmas[row.to]![4]! * 180) / Math.PI : undefined, 3, 3)}
                              {labeledValueWithSigma("y", euler.yaw, !showUtmCoordinates && !showGeographicCoordinates && sensorPoseSigmas[row.to] ? (sensorPoseSigmas[row.to]![5]! * 180) / Math.PI : undefined, 3, 3)}
                            </Stack>
                          </TableCell>
                          <TableCell>{utmOrigin && !showVehicleCoordinates && row.from === utmOrigin.frameId ? "" : formatValue(distance, 3)}</TableCell>
                          <TableCell padding="checkbox" sx={{ width: 44, minWidth: 44, maxWidth: 44 }}><Checkbox checked={(mask & 1) !== 0} onChange={() => toggle(1)} /></TableCell>
                          <TableCell padding="checkbox" sx={{ width: 44, minWidth: 44, maxWidth: 44 }}><Checkbox checked={(mask & 2) !== 0} onChange={() => toggle(2)} /></TableCell>
                          <TableCell padding="checkbox" sx={{ width: 44, minWidth: 44, maxWidth: 44 }}><Checkbox checked={(mask & 4) !== 0} onChange={() => toggle(4)} /></TableCell>
                          <TableCell padding="checkbox" sx={{ width: 44, minWidth: 44, maxWidth: 44 }}><Checkbox checked={(mask & 8) !== 0} onChange={() => toggle(8)} /></TableCell>
                        </TableRow>
                      );
                    })}
                  </TableBody>
                </Table>
              </TableContainer>
            )}
            {tabIndex === 4 && (
              <TableContainer sx={{ maxHeight: "100%" }}>
                <Table stickyHeader size="small">
                  <TableHead><TableRow><TableCell>from</TableCell><TableCell>to</TableCell><TableCell>Translation (in m)</TableCell><TableCell>Euler rotation (in deg.)</TableCell><TableCell>Distance (in m)</TableCell><TableCell>Optimize</TableCell></TableRow></TableHead>
                  <TableBody>
                    {boardPoses.map((row, index) => {
                      const key = `${row.from}::${row.to}`;
                      const checked = boardOptimizeMap[key] ?? true;
                      const euler = quaternionToEulerDegrees(row.rotation);
                      const distance = Math.sqrt(row.translation.x ** 2 + row.translation.y ** 2 + row.translation.z ** 2);
                      return (
                        <TableRow
                          key={`${key}-${index}`}
                          hover
                          onContextMenu={(event) => {
                            event.preventDefault();
                            setSelectedBoardPose(row);
                            setBoardMenuAnchor({ x: event.clientX + 2, y: event.clientY - 6 });
                          }}
                        >
                          <TableCell>{row.from}</TableCell><TableCell>{row.to}</TableCell>
                          <TableCell>{`x: ${formatValue(row.translation.x, 3)}, y: ${formatValue(row.translation.y, 3)}, z: ${formatValue(row.translation.z, 3)}`}</TableCell>
                          <TableCell>{`r: ${formatValue(euler.roll, 3)}, p: ${formatValue(euler.pitch, 3)}, y: ${formatValue(euler.yaw, 3)}`}</TableCell>
                          <TableCell>{formatValue(distance, 3)}</TableCell>
                          <TableCell padding="checkbox">
                            <Checkbox checked={checked} onChange={() => setBoardOptimizeMap((previous) => {
                              const next = { ...previous, [key]: !(previous[key] ?? true) };
                              updateBoardOptimizeMessage(next);
                              return next;
                            })} />
                          </TableCell>
                        </TableRow>
                      );
                    })}
                  </TableBody>
                </Table>
              </TableContainer>
            )}
            {tabIndex === 5 && (
              <IntrinsicsTab states={intrinsicsStates} autoMeasureActive={autoMeasureActive} topics={INTRINSICS_TOPICS} publishRequest={publishRequest} />
            )}
          </Stack>
        </Paper>

        <Stack direction="row" gap={1} flexWrap="wrap">
          <Paper variant="outlined" sx={{ p: 1 }}>
            <Typography variant="subtitle2" gutterBottom>Measurements</Typography>
            <Stack direction="row" gap={1} flexWrap="wrap">
              <Button variant="contained" onClick={() => sendMeasure(false)}>Measure new board pose</Button>
              <Button variant="outlined" onClick={() => sendMeasure(true)}>Amend to last board pose</Button>
              <Button variant="outlined" onClick={sendRemoveLast}>Remove last measurement</Button>
            </Stack>
          </Paper>

          <Paper variant="outlined" sx={{ p: 1 }}>
            <Typography variant="subtitle2" gutterBottom>Calibration</Typography>
            <Stack direction="row" gap={1} flexWrap="wrap">
              <Button variant="outlined" onClick={sendVerify}>Verify</Button>
              <Button variant="contained" onClick={sendSolve}>Solve</Button>
              <Button variant="outlined" onClick={sendReset}>Reset</Button>
              <Button
                variant="outlined"
                title="Computes sigmas for all free parameters (may take a while). Sigmas appear next to the pose values and in the Intrinsics tab."
                onClick={() => publishRequest(TOPICS.requestComputeUncertainties, {})}
              >
                Compute uncertainties
              </Button>
              <FormControlLabel
                sx={{ ml: 1 }}
                control={<Switch checked={previewEnabled} onChange={(_e, checked) => {
                  setPreviewEnabled(checked);
                  publishRequest(TOPICS.requestPreview, { data: checked });
                }} />}
                label="Preview"
              />
            </Stack>
          </Paper>

          <Paper variant="outlined" sx={{ p: 1, minWidth: 360, flex: 1 }}>
            <Stack direction="row" alignItems="baseline" gap={1} style={{ marginBottom: 4 }}>
              <Typography variant="subtitle2">File</Typography>
              <Typography variant="caption" color="text.secondary">
                Path on the machine running extrinsic_sensor_calib
              </Typography>
            </Stack>
            <Stack direction="row" gap={1} flexWrap="wrap" alignItems="center">
              <TextField size="small" value={filePath} onChange={(event) => setFilePath(event.target.value)} sx={{ minWidth: 260, flex: 1 }} />
              <Button variant="outlined" onClick={() => publishRequest(TOPICS.requestSaveToFile, { data: filePath.endsWith(".bin") ? filePath : `${filePath}.bin` })}>Save</Button>
              <Button variant="outlined" title="Loads a .bin session; loading into an existing session merges the measurements (may take a while for large files)." onClick={() => publishRequest(TOPICS.requestLoadFromFile, { data: filePath })}>Load</Button>
            </Stack>
          </Paper>
        </Stack>

        <Accordion disableGutters>
          <AccordionSummary expandIcon={<ExpandMoreIcon />}>
            <Typography variant="subtitle2">Options</Typography>
          </AccordionSummary>
          <AccordionDetails sx={{ pt: 0 }}>
            <Stack direction="row" gap={1} flexWrap="wrap">
              {BOOLEAN_PARAMETERS.map((parameter) => {
                const currentValue = parameterValues[parameter];
                const text = currentValue == undefined ? "Unknown" : currentValue ? "On" : "Off";
                return (
                  <Paper key={parameter} variant="outlined" sx={{ p: 1 }}>
                    <Stack direction="row" alignItems="center" gap={1}>
                      <Typography variant="caption">{parameter}</Typography>
                      <Switch size="small" checked={currentValue === true} onChange={(_event, checked) => setBooleanParameter(parameter, checked)} />
                      <Typography variant="caption">{text}</Typography>
                    </Stack>
                  </Paper>
                );
              })}
            </Stack>
          </AccordionDetails>
        </Accordion>

        <Accordion disableGutters>
          <AccordionSummary expandIcon={<ExpandMoreIcon />}>
            <Typography variant="subtitle2">LiDAR Detector Parameters</Typography>
          </AccordionSummary>
          <AccordionDetails sx={{ pt: 0, maxHeight: 340, overflowY: "auto" }}>
            <Stack direction="column" gap={1}>
              <Stack direction="row" gap={1}>
                <Button variant="outlined" size="small" onClick={receiveCrops}>Receive</Button>
                <Button variant="outlined" size="small" onClick={sendCrops}>Send</Button>
              </Stack>
              {sharedCropMode && (
                <Paper variant="outlined" sx={{ p: 1 }}>
                  <Typography variant="caption">Crop box (base_link, all lidars)</Typography>
                  {sharedCropMismatch && (
                    <Typography variant="caption" display="block" color="warning.main">
                      Detectors currently have different crop values; Send unifies them.
                    </Typography>
                  )}
                  <Stack direction="row" gap={1} flexWrap="wrap" style={{ marginTop: 4 }}>
                    {CROP_BOUND_FIELDS.filter((field) =>
                      field.name.startsWith("auto_crop_window") ? anyAutoCropActive : !allAutoCropActive,
                    ).map((field) => (
                      <TextField
                        key={field.name}
                        size="small"
                        type="number"
                        label={field.name}
                        value={cropDrafts[`shared.${field.name}`] ?? ""}
                        onChange={(event) =>
                          setCropDrafts((previous) => ({ ...previous, [`shared.${field.name}`]: event.target.value }))
                        }
                        sx={{ width: 132 }}
                      />
                    ))}
                  </Stack>
                </Paper>
              )}
              {Object.keys(cropValues).sort().map((lidar) => (
                <Paper key={lidar} variant="outlined" sx={{ p: 1 }}>
                  <Typography variant="caption">{lidar}</Typography>
                  <Typography
                    variant="caption"
                    display="block"
                    color={(lidarStatuses[lidar] ?? "").includes("too wide") ? "warning.main" : "text.secondary"}
                  >
                    {lidarStatuses[lidar] ?? "no detector status yet"}
                  </Typography>
                  {DETECTOR_FIELD_GROUPS.map((group) => (
                    <Stack key={group.title} direction="column" gap={0.5} style={{ marginTop: 4 }}>
                      <Typography variant="caption" color="text.secondary">{group.title}</Typography>
                      <Stack direction="row" gap={1} flexWrap="wrap">
                        {group.fields
                          .filter((field) => !(sharedCropMode && CROP_BOUND_NAMES.has(field.name)))
                          .filter((field) =>
                            autoCropActive(lidar)
                              ? !MANUAL_CROP_FIELD_NAMES.has(field.name)
                              : !field.name.startsWith("auto_crop_window"),
                          )
                          .map((field) =>
                          field.type === "bool" ? (
                            <FormControlLabel
                              key={field.name}
                              label={field.name}
                              control={
                                <Checkbox
                                  size="small"
                                  checked={
                                    (cropDrafts[`${lidar}.${field.name}`] ??
                                      String(cropValues[lidar]?.[field.name] ?? false)) === "true"
                                  }
                                  onChange={(event) =>
                                    setCropDrafts((previous) => ({
                                      ...previous,
                                      [`${lidar}.${field.name}`]: String(event.target.checked),
                                    }))
                                  }
                                />
                              }
                            />
                          ) : (
                            <TextField
                              key={field.name}
                              size="small"
                              type="number"
                              label={field.name}
                              value={cropDrafts[`${lidar}.${field.name}`] ?? ""}
                              onChange={(event) =>
                                setCropDrafts((previous) => ({ ...previous, [`${lidar}.${field.name}`]: event.target.value }))
                              }
                              sx={{ width: 132 }}
                            />
                          ),
                        )}
                      </Stack>
                    </Stack>
                  ))}
                </Paper>
              ))}
              {Object.keys(cropValues).length === 0 && (
                <Typography variant="caption" color="text.secondary">
                  No hole-pattern-detector parameters found.
                </Typography>
              )}
            </Stack>
          </AccordionDetails>
        </Accordion>

        <Menu
          open={sensorMenuAnchor != undefined}
          onClose={() => {
            setSensorSubmenu(null);
            setSensorMenuAnchor(null);
          }}
          anchorReference="anchorPosition"
          anchorPosition={sensorMenuAnchor ? { top: sensorMenuAnchor.y, left: sensorMenuAnchor.x } : undefined}
        >
          <MenuItem
            onClick={(event) => setSensorSubmenu({ kind: "show", anchor: event.currentTarget })}
            onMouseEnter={(event) => {
              if (sensorSubmenu) {
                setSensorSubmenu({ kind: "show", anchor: event.currentTarget });
              }
            }}
          >
            Show
            <KeyboardArrowRightIcon fontSize="small" sx={{ marginLeft: "auto" }} />
          </MenuItem>
          <MenuItem
            onClick={(event) => setSensorSubmenu({ kind: "copy", anchor: event.currentTarget })}
            onMouseEnter={(event) => {
              if (sensorSubmenu) {
                setSensorSubmenu({ kind: "copy", anchor: event.currentTarget });
              }
            }}
          >
            Copy
            <KeyboardArrowRightIcon fontSize="small" sx={{ marginLeft: "auto" }} />
          </MenuItem>
          <MenuItem
            onClick={(event) => setSensorSubmenu({ kind: "reset", anchor: event.currentTarget })}
            onMouseEnter={(event) => {
              if (sensorSubmenu) {
                setSensorSubmenu({ kind: "reset", anchor: event.currentTarget });
              }
            }}
          >
            Reset
            <KeyboardArrowRightIcon fontSize="small" sx={{ marginLeft: "auto" }} />
          </MenuItem>
        </Menu>
        <Menu
          open={sensorSubmenu?.kind === "show"}
          anchorEl={sensorSubmenu?.anchor}
          onClose={() => setSensorSubmenu(null)}
          anchorOrigin={{ vertical: "top", horizontal: "right" }}
          transformOrigin={{ vertical: "top", horizontal: "left" }}
        >
          <MenuItem
            dense
            onClick={() => {
              setShowVehicleCoordinates(false);
              setShowUtmCoordinates(false);
              setShowGeographicCoordinates(false);
            }}
          >
            <Radio checked={!showVehicleCoordinates && !showUtmCoordinates && !showGeographicCoordinates} size="small" disableRipple sx={{ padding: 0, marginRight: 1 }} />
            Full pose
          </MenuItem>
          <MenuItem
            dense
            onClick={() => {
              setShowVehicleCoordinates(true);
              setShowUtmCoordinates(false);
              setShowGeographicCoordinates(false);
            }}
          >
            <Radio checked={showVehicleCoordinates} size="small" disableRipple sx={{ padding: 0, marginRight: 1 }} />
            Vehicle coordinate axes convention (ISO 8855)
          </MenuItem>
          <MenuItem
            dense
            disabled={!utmSensorPoses}
            onClick={() => {
              setShowVehicleCoordinates(false);
              setShowUtmCoordinates(true);
              setShowGeographicCoordinates(false);
            }}
          >
            <Radio
              checked={showUtmCoordinates && !showVehicleCoordinates}
              size="small"
              disableRipple
              disabled={!utmSensorPoses}
              sx={{ padding: 0, marginRight: 1 }}
            />
            UTM coordinates
          </MenuItem>
          <MenuItem
            dense
            disabled={!geographicSensorPoses}
            onClick={() => {
              setShowVehicleCoordinates(false);
              setShowUtmCoordinates(false);
              setShowGeographicCoordinates(true);
            }}
          >
            <Radio
              checked={showGeographicCoordinates && !showVehicleCoordinates}
              size="small"
              disableRipple
              disabled={!geographicSensorPoses}
              sx={{ padding: 0, marginRight: 1 }}
            />
            WGS84
          </MenuItem>
        </Menu>
        <Menu
          open={sensorSubmenu?.kind === "copy"}
          anchorEl={sensorSubmenu?.anchor}
          onClose={() => setSensorSubmenu(null)}
          anchorOrigin={{ vertical: "top", horizontal: "right" }}
          transformOrigin={{ vertical: "top", horizontal: "left" }}
        >
          <MenuItem
            onClick={() => {
              if (!selectedSensorPose) {
                return;
              }
              if (copyUseGeographicCoordinates && geographicSensorPoses) {
                const geographicPose = geographicSensorPoses.find((p) => p.to === selectedSensorPose.to);
                if (!geographicPose) {
                  return;
                }
                const q = geographicPose.rotation;
                const position = `latitude: ${geographicPose.latitude.toFixed(9)}, longitude: ${geographicPose.longitude.toFixed(9)}, altitude: ${geographicPose.altitude.toFixed(6)}`;
                if (copyUseQuaternions) {
                  writeClipboard(
                    `pose: {${position}, q_x: ${q.x.toFixed(16)}, q_y: ${q.y.toFixed(16)}, q_z: ${q.z.toFixed(16)}, q_w: ${q.w.toFixed(16)}}`,
                  );
                } else {
                  const euler = copyUseDegrees ? quaternionToEulerDegrees(q) : quaternionToEulerRadians(q);
                  writeClipboard(
                    `pose: {${position}, roll: ${euler.roll.toFixed(16)}, pitch: ${euler.pitch.toFixed(16)}, yaw: ${euler.yaw.toFixed(16)}}`,
                  );
                }
                setSensorSubmenu(null);
                setSensorMenuAnchor(null);
                return;
              }
              const poseKey = `${selectedSensorPose.from}::${selectedSensorPose.to}`;
              const utmPoseByTo = copyUseUtmCoordinates && utmSensorPoses
                ? utmSensorPoses.find((p) => p.to === selectedSensorPose.to)
                : undefined;
              const sourcePose =
                utmPoseByTo ??
                (copyUseVehicleCoordinates && vehiclePoseByKey[poseKey] != undefined
                  ? vehiclePoseByKey[poseKey]
                  : originalPoseByKey[poseKey] ?? selectedSensorPose);
              if (!sourcePose) {
                return;
              }
              const utmPose =
                !copyUseVehicleCoordinates && utmOrigin && sourcePose.from === utmOrigin.frameId
                  ? {
                      ...sourcePose,
                      translation: {
                        x: utmOrigin.easting + sourcePose.translation.x,
                        y: utmOrigin.northing + sourcePose.translation.y,
                        z: utmOrigin.altitude + sourcePose.translation.z,
                      },
                    }
                  : sourcePose;
              const pose = copyUseInversePose ? inversePose(utmPose) : utmPose;
              const t = pose.translation;
              const q = pose.rotation;
              if (copyUseQuaternions) {
                writeClipboard(
                  `pose: {x: ${t.x.toFixed(6)}, y: ${t.y.toFixed(6)}, z: ${t.z.toFixed(6)}, q_x: ${q.x.toFixed(16)}, q_y: ${q.y.toFixed(16)}, q_z: ${q.z.toFixed(16)}, q_w: ${q.w.toFixed(16)}}`,
                );
              } else {
                const euler = copyUseDegrees ? quaternionToEulerDegrees(q) : quaternionToEulerRadians(q);
                writeClipboard(
                  `pose: {x: ${t.x.toFixed(6)}, y: ${t.y.toFixed(6)}, z: ${t.z.toFixed(6)}, roll: ${euler.roll.toFixed(16)}, pitch: ${euler.pitch.toFixed(16)}, yaw: ${euler.yaw.toFixed(16)}}`,
                );
              }
              setSensorSubmenu(null);
              setSensorMenuAnchor(null);
            }}
          >
            Copy to clipboard
          </MenuItem>
          <Divider />
          <MenuItem dense onClick={() => setCopyUseQuaternions(true)}>
            <Radio checked={copyUseQuaternions} size="small" disableRipple sx={{ padding: 0, marginRight: 1 }} />
            Quaternions
          </MenuItem>
          <MenuItem dense onClick={() => setCopyUseQuaternions(false)}>
            <Radio checked={!copyUseQuaternions} size="small" disableRipple sx={{ padding: 0, marginRight: 1 }} />
            Euler angles
          </MenuItem>
          <Divider />
          <MenuItem dense disabled={copyUseQuaternions} onClick={() => setCopyUseDegrees(true)}>
            <Radio
              checked={copyUseDegrees}
              size="small"
              disableRipple
              disabled={copyUseQuaternions}
              sx={{ padding: 0, marginRight: 1 }}
            />
            Degrees
          </MenuItem>
          <MenuItem dense disabled={copyUseQuaternions} onClick={() => setCopyUseDegrees(false)}>
            <Radio
              checked={!copyUseDegrees}
              size="small"
              disableRipple
              disabled={copyUseQuaternions}
              sx={{ padding: 0, marginRight: 1 }}
            />
            Radians
          </MenuItem>
          <Divider />
          <MenuItem
            dense
            onClick={() => {
              setCopyUseVehicleCoordinates(false);
              setCopyUseUtmCoordinates(false);
              setCopyUseGeographicCoordinates(false);
            }}
          >
            <Radio
              checked={!copyUseVehicleCoordinates && !copyUseUtmCoordinates && !copyUseGeographicCoordinates}
              size="small"
              disableRipple
              sx={{ padding: 0, marginRight: 1 }}
            />
            Full pose
          </MenuItem>
          <MenuItem
            dense
            onClick={() => {
              setCopyUseVehicleCoordinates(true);
              setCopyUseUtmCoordinates(false);
              setCopyUseGeographicCoordinates(false);
            }}
          >
            <Radio
              checked={copyUseVehicleCoordinates}
              size="small"
              disableRipple
              sx={{ padding: 0, marginRight: 1 }}
            />
            Vehicle coordinate axes convention (ISO 8855)
          </MenuItem>
          <MenuItem
            dense
            disabled={!utmSensorPoses}
            onClick={() => {
              setCopyUseUtmCoordinates(true);
              setCopyUseVehicleCoordinates(false);
              setCopyUseGeographicCoordinates(false);
            }}
          >
            <Radio
              checked={copyUseUtmCoordinates && !copyUseVehicleCoordinates}
              size="small"
              disableRipple
              disabled={!utmSensorPoses}
              sx={{ padding: 0, marginRight: 1 }}
            />
            UTM coordinates
          </MenuItem>
          <MenuItem
            dense
            disabled={!geographicSensorPoses}
            onClick={() => {
              setCopyUseGeographicCoordinates(true);
              setCopyUseUtmCoordinates(false);
              setCopyUseVehicleCoordinates(false);
            }}
          >
            <Radio
              checked={copyUseGeographicCoordinates && !copyUseVehicleCoordinates}
              size="small"
              disableRipple
              disabled={!geographicSensorPoses}
              sx={{ padding: 0, marginRight: 1 }}
            />
            WGS84
          </MenuItem>
          <Divider />
          <MenuItem dense disabled={copyUseGeographicCoordinates} onClick={() => setCopyUseInversePose((previous) => !previous)}>
            <Checkbox checked={copyUseInversePose} size="small" disableRipple disabled={copyUseGeographicCoordinates} sx={{ padding: 0, marginRight: 1 }} />
            Inverse pose
          </MenuItem>
        </Menu>
        <Menu
          open={sensorSubmenu?.kind === "reset"}
          anchorEl={sensorSubmenu?.anchor}
          onClose={() => setSensorSubmenu(null)}
          anchorOrigin={{ vertical: "top", horizontal: "right" }}
          transformOrigin={{ vertical: "top", horizontal: "left" }}
        >
          <MenuItem
            onClick={() => {
              publishResetSensorPose(0);
              setSensorSubmenu(null);
              setSensorMenuAnchor(null);
            }}
          >
            Reset sensor pose from initial tf
          </MenuItem>
          <MenuItem
            onClick={() => {
              publishResetSensorPose(1);
              setSensorSubmenu(null);
              setSensorMenuAnchor(null);
            }}
          >
            Reset sensor pose from current tf
          </MenuItem>
          <MenuItem
            onClick={() => {
              publishResetSensorPose(2);
              setSensorSubmenu(null);
              setSensorMenuAnchor(null);
            }}
          >
            Reset sensor pose to zero
          </MenuItem>
          <Divider />
          <MenuItem dense onClick={() => setResetOnlySelectedComponents(false)}>
            <Radio
              checked={!resetOnlySelectedComponents}
              size="small"
              disableRipple
              sx={{ padding: 0, marginRight: 1 }}
            />
            Full pose
          </MenuItem>
          <MenuItem dense onClick={() => setResetOnlySelectedComponents(true)}>
            <Radio
              checked={resetOnlySelectedComponents}
              size="small"
              disableRipple
              sx={{ padding: 0, marginRight: 1 }}
            />
            Only selected components
          </MenuItem>
        </Menu>

        <Menu
          open={boardMenuAnchor != undefined}
          onClose={() => setBoardMenuAnchor(null)}
          anchorReference="anchorPosition"
          anchorPosition={boardMenuAnchor ? { top: boardMenuAnchor.y, left: boardMenuAnchor.x } : undefined}
        >
          <MenuItem
            onClick={() => {
              if (!selectedBoardPose) {
                return;
              }
              publishRequest(TOPICS.requestResetBoardPose, {
                from_frame_id: selectedBoardPose.from,
                to_frame_id: selectedBoardPose.to,
                mode: 0,
                reset_translation_x: true,
                reset_translation_y: true,
                reset_translation_z: true,
                reset_rotation: true,
              });
              setBoardMenuAnchor(null);
            }}
          >
            Reset board pose
          </MenuItem>
        </Menu>
      </Stack>
    </ThemeProvider>
  );
}

export function initExtrinsicSensorCalibPanel(context: PanelExtensionContext): () => void {
  const root = createRoot(context.panelElement);
  root.render(<ExtrinsicSensorCalibPanel context={context} />);
  return () => {
    root.unmount();
  };
}
