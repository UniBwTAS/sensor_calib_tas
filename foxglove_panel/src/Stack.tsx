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

import { useTheme } from "@mui/material";
import { CSSProperties, PropsWithChildren, forwardRef } from "react";

// Small flexbox layout helper with the prop API the panel uses. `gap*` and
// `padding*` values are given in MUI theme.spacing() units.
export type StackProps = {
  className?: string;
  direction?: CSSProperties["flexDirection"];
  fullHeight?: boolean;
  fullWidth?: boolean;
  inline?: boolean;
  justifyContent?: CSSProperties["justifyContent"];
  alignItems?: CSSProperties["alignItems"];
  alignContent?: CSSProperties["alignContent"];
  alignSelf?: CSSProperties["alignSelf"];
  gap?: number;
  gapX?: number;
  gapY?: number;
  overflow?: CSSProperties["overflow"];
  overflowX?: CSSProperties["overflowX"];
  overflowY?: CSSProperties["overflowY"];
  padding?: number;
  paddingX?: number;
  paddingY?: number;
  paddingTop?: number;
  paddingBottom?: number;
  paddingLeft?: number;
  paddingRight?: number;
  paddingBlock?: number;
  paddingBlockStart?: number;
  paddingBlockEnd?: number;
  paddingInline?: number;
  paddingInlineStart?: number;
  paddingInlineEnd?: number;
  position?: CSSProperties["position"];
  testId?: string;
  flex?: CSSProperties["flex"];
  flexGrow?: CSSProperties["flexGrow"];
  flexShrink?: CSSProperties["flexShrink"];
  flexBasis?: CSSProperties["flexBasis"];
  flexWrap?: CSSProperties["flexWrap"];
  order?: CSSProperties["order"];
  zeroMinWidth?: boolean;
  style?: CSSProperties;
  title?: string;
  onPointerDown?: React.DOMAttributes<HTMLDivElement>["onPointerDown"];
  onPointerEnter?: React.DOMAttributes<HTMLDivElement>["onPointerEnter"];
  onPointerLeave?: React.DOMAttributes<HTMLDivElement>["onPointerLeave"];
  onPointerMove?: React.DOMAttributes<HTMLDivElement>["onPointerMove"];
  onPointerOver?: React.DOMAttributes<HTMLDivElement>["onPointerOver"];
  onPointerUp?: React.DOMAttributes<HTMLDivElement>["onPointerUp"];
};

export default forwardRef<HTMLDivElement, PropsWithChildren<StackProps>>(function Stack(
  props,
  ref,
): React.JSX.Element {
  const theme = useTheme();
  const sp = (n: number): string | number => theme.spacing(n);

  const {
    children,
    className,
    direction = "column",
    flex,
    flexBasis,
    flexGrow,
    flexShrink,
    flexWrap,
    fullHeight = false,
    fullWidth = false,
    gap,
    gapX,
    gapY,
    inline = false,
    justifyContent,
    alignItems,
    alignContent,
    alignSelf,
    order,
    overflow,
    overflowX,
    overflowY,
    padding,
    paddingBottom,
    paddingLeft,
    paddingRight,
    paddingTop,
    paddingX,
    paddingY,
    paddingBlock,
    paddingBlockStart,
    paddingBlockEnd,
    paddingInline,
    paddingInlineStart,
    paddingInlineEnd,
    position,
    testId,
    style,
    zeroMinWidth = false,
    ...rest
  } = props;

  const computed: CSSProperties = {
    display: inline ? "inline-flex" : "flex",
    flexDirection: direction,
    flex,
    flexBasis,
    flexShrink,
    flexGrow,
    flexWrap,
    justifyContent,
    alignItems,
    alignContent,
    alignSelf,
    order,
    overflow,
    overflowX,
    overflowY,
    position,
    ...(zeroMinWidth && { minWidth: 0 }),
    ...(fullHeight && { height: "100%" }),
    ...(fullWidth && { width: "100%" }),
    ...(gap != undefined && { gap: sp(gap) }),
    ...(gapX != undefined && { rowGap: sp(gapX) }),
    ...(gapY != undefined && { columnGap: sp(gapY) }),
    ...(padding != undefined && { padding: sp(padding) }),
    ...(paddingX != undefined && { paddingLeft: sp(paddingX), paddingRight: sp(paddingX) }),
    ...(paddingY != undefined && { paddingTop: sp(paddingY), paddingBottom: sp(paddingY) }),
    ...(paddingTop != undefined && { paddingTop: sp(paddingTop) }),
    ...(paddingBottom != undefined && { paddingBottom: sp(paddingBottom) }),
    ...(paddingLeft != undefined && { paddingLeft: sp(paddingLeft) }),
    ...(paddingRight != undefined && { paddingRight: sp(paddingRight) }),
    ...(paddingBlock != undefined && { paddingBlock: sp(paddingBlock) }),
    ...(paddingBlockStart != undefined && { paddingBlockStart: sp(paddingBlockStart) }),
    ...(paddingBlockEnd != undefined && { paddingBlockEnd: sp(paddingBlockEnd) }),
    ...(paddingInline != undefined && { paddingInline: sp(paddingInline) }),
    ...(paddingInlineStart != undefined && { paddingInlineStart: sp(paddingInlineStart) }),
    ...(paddingInlineEnd != undefined && { paddingInlineEnd: sp(paddingInlineEnd) }),
    ...style,
  };

  return (
    <div ref={ref} className={className} style={computed} data-testid={testId} {...rest}>
      {children}
    </div>
  );
});
