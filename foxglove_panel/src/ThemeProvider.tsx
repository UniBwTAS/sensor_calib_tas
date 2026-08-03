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

import { ScopedCssBaseline, ThemeProvider as MuiThemeProvider, createTheme } from "@mui/material";
import { PropsWithChildren, useMemo } from "react";

// Minimal standalone theme so the panel's MUI components and the vendored Stack
// (which reads theme.spacing) render consistently when the panel runs as a
// Foxglove/Lichtblick extension, outside the host app's own ThemeProvider.
export default function ThemeProvider({
  isDark = true,
  children,
}: PropsWithChildren<{ isDark?: boolean }>): React.JSX.Element {
  const theme = useMemo(() => createTheme({ palette: { mode: isDark ? "dark" : "light" } }), [isDark]);
  return (
    <MuiThemeProvider theme={theme}>
      <ScopedCssBaseline style={{ height: "100%" }}>{children}</ScopedCssBaseline>
    </MuiThemeProvider>
  );
}
