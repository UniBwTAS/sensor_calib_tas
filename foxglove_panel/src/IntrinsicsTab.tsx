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
  Button,
  Checkbox,
  Menu,
  MenuItem,
  Table,
  TableBody,
  TableCell,
  TableContainer,
  TableHead,
  TableRow,
  TextField,
  Typography,
} from "@mui/material";
import { useEffect, useMemo, useState } from "react";

import { MessageDefinition } from "@foxglove/message-definition";
import Stack from "./Stack";

export type IntrinsicsCameraState = {
  frameId: string;
  optimizable: boolean;
  optimizeK: boolean;
  optimizeD: boolean;
  numHandheldSnapshots: number;
  cameraModel: string;
  k: number[];
  d: number[];
  sigmaK: number[];
  sigmaD: number[];
};

export type IntrinsicsTopics = {
  intrinsicsToOptimize: string;
  resetIntrinsics: string;
  computeUncertainties: string;
  writeCameraInfoYaml: string;
  autoMeasure: string;
};

const RESET_MODE_TRIVIAL = 0;
const RESET_MODE_CAMERA_INFO = 1;
const CAMERA_MODELS = ["plumb_bob", "rational_polynomial"] as const;

export function intrinsicsRequestSchemas(topics: IntrinsicsTopics): [string, string][] {
  return [
    [topics.intrinsicsToOptimize, "sensor_calib_msgs/msg/OptimizeIntrinsicsArray"],
    [topics.resetIntrinsics, "sensor_calib_msgs/msg/ResetIntrinsics"],
    [topics.computeUncertainties, "std_msgs/msg/Empty"],
    [topics.writeCameraInfoYaml, "std_msgs/msg/String"],
    [topics.autoMeasure, "std_msgs/msg/Bool"],
  ];
}

export const intrinsicsPublishDatatypes: [string, MessageDefinition][] = [
  [
    "sensor_calib_msgs/msg/OptimizeIntrinsics",
    {
      name: "sensor_calib_msgs/msg/OptimizeIntrinsics",
      definitions: [
        { type: "string", name: "frame_id", isArray: false, isComplex: false },
        { type: "string", name: "camera_model", isArray: false, isComplex: false },
        { type: "bool", name: "optimize_k", isArray: false, isComplex: false },
        { type: "bool", name: "optimize_d", isArray: false, isComplex: false },
      ],
    },
  ],
  [
    "sensor_calib_msgs/msg/OptimizeIntrinsicsArray",
    {
      name: "sensor_calib_msgs/msg/OptimizeIntrinsicsArray",
      definitions: [
        { type: "std_msgs/Header", name: "header", isArray: false, isComplex: true },
        { type: "sensor_calib_msgs/OptimizeIntrinsics", name: "cameras", isArray: true, isComplex: true },
      ],
    },
  ],
  [
    "sensor_calib_msgs/msg/ResetIntrinsics",
    {
      name: "sensor_calib_msgs/msg/ResetIntrinsics",
      definitions: [
        { type: "string", name: "frame_id", isArray: false, isComplex: false },
        { type: "uint8", name: "mode", isArray: false, isComplex: false },
      ],
    },
  ],
];

function asObject(value: unknown): Record<string, unknown> | undefined {
  return value != undefined && typeof value === "object" ? (value as Record<string, unknown>) : undefined;
}
function asNumberArray(value: unknown): number[] {
  if (Array.isArray(value)) {
    return value.map((entry) => Number(entry));
  }
  if (ArrayBuffer.isView(value)) {
    return Array.from(value as unknown as ArrayLike<number>, (entry) => Number(entry));
  }
  return [];
}

export function parseAutoMeasureActive(message: unknown): boolean {
  return asObject(message)?.["auto_measure_active"] === true;
}

export function parseIntrinsicsStates(message: unknown): IntrinsicsCameraState[] {
  const states = asObject(message)?.["states"];
  if (!Array.isArray(states)) {
    return [];
  }
  return states.map((entry) => {
    const state = asObject(entry);
    const current = asObject(state?.["current"]);
    return {
      frameId: typeof state?.["frame_id"] === "string" ? state["frame_id"] : "",
      optimizable: state?.["optimizable"] === true,
      optimizeK: state?.["optimize_k"] === true,
      optimizeD: state?.["optimize_d"] === true,
      numHandheldSnapshots: Number(state?.["num_handheld_snapshots"] ?? 0),
      cameraModel: typeof current?.["camera_model"] === "string" ? current["camera_model"] : "plumb_bob",
      k: asNumberArray(current?.["k"]),
      d: asNumberArray(current?.["d"]),
      sigmaK: asNumberArray(state?.["sigma_k"]),
      sigmaD: asNumberArray(state?.["sigma_d"]),
    };
  });
}

const K_LABELS = ["fx", "fy", "cx", "cy"];
const D_LABELS = ["k1", "k2", "p1", "p2", "k3", "k4", "k5", "k6"];

function intrinsicsClipboardValues(state: IntrinsicsCameraState): string {
  const numDistortion = state.cameraModel === "rational_polynomial" ? 8 : 5;
  return [
    ...state.k.map((value, index) => `${K_LABELS[index]}=${value}`),
    ...state.d.slice(0, numDistortion).map((value, index) => `${D_LABELS[index]}=${value}`),
  ].join(", ");
}

function intrinsicsClipboardText(state: IntrinsicsCameraState): string {
  const [fx, fy, cx, cy] = [state.k[0] ?? 0, state.k[1] ?? 0, state.k[2] ?? 0, state.k[3] ?? 0];
  const numDistortion = state.cameraModel === "rational_polynomial" ? 8 : 5;
  return [
    `camera_name: ${state.frameId}`,
    `camera_matrix:`,
    `  rows: 3`,
    `  cols: 3`,
    `  data: [${fx}, 0, ${cx}, 0, ${fy}, ${cy}, 0, 0, 1]`,
    `distortion_model: ${state.cameraModel}`,
    `distortion_coefficients:`,
    `  rows: 1`,
    `  cols: ${numDistortion}`,
    `  data: [${state.d.slice(0, numDistortion).join(", ")}]`,
  ].join("\n");
}

function formatWithSigma(value: number | undefined, sigma: number | undefined, digits: number): JSX.Element {
  return (
    <Stack>
      <span>{(value ?? 0).toFixed(digits)}</span>
      {sigma != undefined && sigma > 0 && (
        <Typography variant="caption" color="text.secondary">
          ±{sigma.toFixed(digits)}
        </Typography>
      )}
    </Stack>
  );
}

type IntrinsicsTabProps = {
  states: IntrinsicsCameraState[];
  autoMeasureActive: boolean;
  topics: IntrinsicsTopics;
  publishRequest: (topic: string, message: unknown) => void;
};

export function IntrinsicsTab({ states, autoMeasureActive, topics, publishRequest }: IntrinsicsTabProps): JSX.Element {
  const [yamlDirectory, setYamlDirectory] = useState("/tmp");
  const [contextMenu, setContextMenu] = useState<{ x: number; y: number; frameId: string } | null>(null);
  const [pendingPatches, setPendingPatches] = useState<Record<string, Partial<IntrinsicsCameraState>>>({});

  useEffect(() => {
    setPendingPatches((previous) => {
      const next: Record<string, Partial<IntrinsicsCameraState>> = {};
      for (const [frameId, patch] of Object.entries(previous)) {
        const state = states.find((entry) => entry.frameId === frameId);
        const applied =
          state != undefined &&
          Object.entries(patch).every(
            ([key, value]) => (state as unknown as Record<string, unknown>)[key] === value,
          );
        if (!applied) {
          next[frameId] = patch;
        }
      }
      return Object.keys(next).length === Object.keys(previous).length ? previous : next;
    });
  }, [states]);

  const effectiveStates = useMemo(
    () =>
      states.map((state) =>
        pendingPatches[state.frameId] ? { ...state, ...pendingPatches[state.frameId] } : state,
      ),
    [states, pendingPatches],
  );

  const publishOptimizeStates = (changedFrameId: string, patch: Partial<IntrinsicsCameraState>) => {
    setPendingPatches((previous) => ({
      ...previous,
      [changedFrameId]: { ...previous[changedFrameId], ...patch },
    }));
    const cameras = effectiveStates.map((state) => {
      const effective = state.frameId === changedFrameId ? { ...state, ...patch } : state;
      return {
        frame_id: effective.frameId,
        camera_model: effective.cameraModel,
        optimize_k: effective.optimizeK,
        optimize_d: effective.optimizeD,
      };
    });
    publishRequest(topics.intrinsicsToOptimize, { cameras });
  };

  const publishReset = (frameId: string, mode: number) => {
    publishRequest(topics.resetIntrinsics, { frame_id: frameId, mode });
    setContextMenu(null);
  };

  const copyIntrinsics = (frameId: string, valuesOnly: boolean) => {
    const state = effectiveStates.find((entry) => entry.frameId === frameId);
    if (state) {
      void navigator.clipboard?.writeText(
        valuesOnly ? intrinsicsClipboardValues(state) : intrinsicsClipboardText(state),
      );
    }
    setContextMenu(null);
  };

  const toggleAutoMeasure = (active: boolean) => {
    publishRequest(topics.autoMeasure, { data: active });
  };

  return (
    <Stack gap={1} padding={1} fullHeight style={{ overflow: "auto" }}>
      <Stack direction="row" gap={1} alignItems="center" style={{ flexWrap: "wrap" }}>
        <Button
          variant={autoMeasureActive ? "outlined" : "contained"}
          color={autoMeasureActive ? "inherit" : "primary"}
          size="small"
          onClick={() => toggleAutoMeasure(!autoMeasureActive)}
        >
          {autoMeasureActive ? "Stop auto-capture" : "Start auto-capture"}
        </Button>
        <TextField
          size="small"
          placeholder="camera_info yaml directory"
          title="Directory of the camera_info yaml files configured per camera (yaml_file), empty uses the yaml_dir parameter"
          value={yamlDirectory}
          onChange={(event) => setYamlDirectory(event.target.value)}
          style={{ minWidth: 240 }}
        />
        <Button
          size="small"
          variant="outlined"
          title="Updates camera_matrix, distortion_model, distortion_coefficients, and projection_matrix in the camera_info yaml file configured per camera (yaml_file) and creates missing files"
          onClick={() => publishRequest(topics.writeCameraInfoYaml, { data: yamlDirectory })}
        >
          Write yaml
        </Button>
      </Stack>

      <TableContainer>
        <Table size="small" stickyHeader>
          <TableHead>
            <TableRow>
              <TableCell rowSpan={2}>Camera</TableCell>
              <TableCell rowSpan={2}>Model</TableCell>
              <TableCell colSpan={2} align="center">Optimize</TableCell>
              <TableCell rowSpan={2} align="right">fx</TableCell>
              <TableCell rowSpan={2} align="right">fy</TableCell>
              <TableCell rowSpan={2} align="right">cx</TableCell>
              <TableCell rowSpan={2} align="right">cy</TableCell>
              <TableCell rowSpan={2}>D</TableCell>
              <TableCell rowSpan={2} align="right">Snapshots</TableCell>
            </TableRow>
            <TableRow>
              <TableCell align="center" sx={{ width: 44, minWidth: 44 }}>K</TableCell>
              <TableCell align="center" sx={{ width: 44, minWidth: 44 }}>D</TableCell>
            </TableRow>
          </TableHead>
          <TableBody>
            {effectiveStates.map((state) => {
              const numDistortion = state.cameraModel === "rational_polynomial" ? 8 : 5;
              const initialized = state.k.some((value) => value !== 0);
              return (
                <TableRow
                  key={state.frameId}
                  hover
                  onContextMenu={(event) => {
                    event.preventDefault();
                    setContextMenu({ x: event.clientX, y: event.clientY, frameId: state.frameId });
                  }}
                >
                  <TableCell>{state.frameId}</TableCell>
                  <TableCell>
                    <TextField
                      select
                      size="small"
                      variant="standard"
                      value={state.cameraModel}
                      disabled={!state.optimizable}
                      onChange={(event) => publishOptimizeStates(state.frameId, { cameraModel: event.target.value })}
                    >
                      {CAMERA_MODELS.map((model) => (
                        <MenuItem key={model} value={model}>
                          {model}
                        </MenuItem>
                      ))}
                    </TextField>
                  </TableCell>
                  <TableCell align="center" padding="checkbox" sx={{ width: 44, minWidth: 44 }}>
                    <Checkbox
                      size="small"
                      checked={state.optimizeK}
                      disabled={!state.optimizable}
                      title={state.optimizable ? undefined : "rectified image or unknown intrinsics"}
                      onChange={(event) => publishOptimizeStates(state.frameId, { optimizeK: event.target.checked })}
                    />
                  </TableCell>
                  <TableCell align="center" padding="checkbox" sx={{ width: 44, minWidth: 44 }}>
                    <Checkbox
                      size="small"
                      checked={state.optimizeD}
                      disabled={!state.optimizable}
                      title={state.optimizable ? undefined : "rectified image or unknown intrinsics"}
                      onChange={(event) => publishOptimizeStates(state.frameId, { optimizeD: event.target.checked })}
                    />
                  </TableCell>
                  <TableCell align="right">{initialized ? formatWithSigma(state.k[0], state.sigmaK[0], 2) : "\u2014"}</TableCell>
                  <TableCell align="right">{initialized ? formatWithSigma(state.k[1], state.sigmaK[1], 2) : "\u2014"}</TableCell>
                  <TableCell align="right">{initialized ? formatWithSigma(state.k[2], state.sigmaK[2], 2) : "\u2014"}</TableCell>
                  <TableCell align="right">{initialized ? formatWithSigma(state.k[3], state.sigmaK[3], 2) : "\u2014"}</TableCell>
                  <TableCell>
                    {initialized ? (
                      <Stack direction="row" gap={1} style={{ fontFamily: "monospace" }}>
                        {state.d.slice(0, numDistortion).map((value, index) => (
                          <span key={index}>{formatWithSigma(value, state.sigmaD[index], 4)}</span>
                        ))}
                      </Stack>
                    ) : (
                      <Typography variant="caption" style={{ fontFamily: "monospace" }}>
                        not initialized (no image size yet)
                      </Typography>
                    )}
                  </TableCell>
                  <TableCell align="right">{state.numHandheldSnapshots}</TableCell>
                </TableRow>
              );
            })}
            {effectiveStates.length === 0 && (
              <TableRow>
                <TableCell colSpan={10}>
                  <Typography variant="body2" color="text.secondary">
                    No intrinsics received yet.
                  </Typography>
                </TableCell>
              </TableRow>
            )}
          </TableBody>
        </Table>
      </TableContainer>

      <Menu
        open={contextMenu != null}
        onClose={() => setContextMenu(null)}
        anchorReference="anchorPosition"
        anchorPosition={contextMenu ? { top: contextMenu.y, left: contextMenu.x } : undefined}
      >
        <MenuItem onClick={() => contextMenu && publishReset(contextMenu.frameId, RESET_MODE_TRIVIAL)}>
          Reset to trivial initialization
        </MenuItem>
        <MenuItem onClick={() => contextMenu && publishReset(contextMenu.frameId, RESET_MODE_CAMERA_INFO)}>
          Reset to camera_info
        </MenuItem>
        <MenuItem onClick={() => contextMenu && copyIntrinsics(contextMenu.frameId, false)}>
          Copy intrinsics (yaml)
        </MenuItem>
        <MenuItem onClick={() => contextMenu && copyIntrinsics(contextMenu.frameId, true)}>
          Copy intrinsics (values only)
        </MenuItem>
      </Menu>
    </Stack>
  );
}
