import React, { useMemo } from "react";
import { Position, useStore } from "@xyflow/react";
import LabeledInput from "./LabeledInput";
import HintText from "./HintText";
import HandleWithLabel from "../HandleWithLabel";
import { resolveFollowerInputs } from "../ros2-helpers/path_follower";

/**
 * Shared input handles + fallback fields for path-follower blocks
 * (SDCS Roadmap, Pure Pursuit). Every follower connects the same way:
 *
 *   steering   ← Stanley Controller / Pure Pursuit  (steering out)
 *   speed ctrl ← PID Controller                     (action out)
 *   v_ref      ← Numeric Setpoint / Constant Float
 *   lookahead  ← Numeric Setpoint / Constant Float
 *   goal tol   ← Numeric Setpoint / Constant Float
 *   correction ← Float32 steering errors (Lane Detection, LIDAR Centering, ...),
 *                direct or through a PID Controller — many allowed
 *   speed limit← Float32 speed caps (Traffic Light / Pedestrian Detector) — many
 *   stop       ← any Bool publisher (Obstacle Detector, ...) — many allowed
 */
export const FOLLOWER_HANDLES = [
  { id: "steering",      label: "steering",   color: "green",  title: "Stanley Controller or Pure Pursuit (steering out)" },
  { id: "speed",         label: "speed ctrl", color: "orange", title: "PID Controller (speed loop gains)" },
  { id: "speedRef",      label: "v_ref",      color: "purple", title: "Numeric Setpoint, or Constant Float (live topic)" },
  { id: "lookahead",     label: "lookahead",  color: "purple", title: "Numeric Setpoint / Constant Float" },
  { id: "goalTolerance", label: "goal tol",   color: "purple", title: "Numeric Setpoint / Constant Float" },
  { id: "correction",    label: "correction", color: "blue",   title: "Float32 steering error (+ = target right): Lane Detection, LIDAR Centering — direct or via a PID. Many allowed" },
  { id: "speedLimit",    label: "speed limit", color: "purple", title: "Float32 speed cap in m/s (< 0 = none): Traffic Light / Pedestrian Detector. Lowest wins" },
  { id: "stop",          label: "stop",       color: "red",    title: "Any std_msgs/Bool publisher (Obstacle Detector, ...) — many allowed" },
];

const fmt = (v) => (Number.isFinite(Number(v)) ? Number(v).toFixed(2) : "?");

export function useFollowerInputs(id) {
  const nodes = useStore((s) => s.nodes);
  const edges = useStore((s) => s.edges);
  return useMemo(() => resolveFollowerInputs(id, nodes, edges), [id, nodes, edges]);
}

export function FollowerHandles({ exclude = [] }) {
  const shown = FOLLOWER_HANDLES.filter((h) => !exclude.includes(h.id));
  return shown.map((h, i) => (
    <HandleWithLabel
      key={h.id}
      type="target"
      position={Position.Left}
      id={h.id}
      label={h.label}
      title={h.title}
      color={h.color}
      top={`${10 + i * 8}%`}
    />
  ));
}

/**
 * Fallback fields: each one is used only while its input handle is empty; a
 * wired input locks the field and shows the incoming value instead.
 * `values` = { speed, lookahead, goalTolerance, stopTopics, correctionGain }
 * `onChange(key)` returns the field's change handler.
 */
export function FollowerFields({ inputs, values, onChange, ownLookahead = false }) {
  const { steering, speedPid, speedRef, stopSources, corrections, speedLimits } = inputs;
  const lookaheadIn = inputs.lookahead?.value ?? (ownLookahead ? null : steering?.lookahead) ?? null;
  const goalTolIn = inputs.goalTolerance?.value ?? null;
  const refText = speedRef?.topic
    ? `${speedRef.topic} (live)`
    : `${fmt(speedRef?.value ?? values.speed)} m/s`;

  const steeringText = ownLookahead
    ? "Pure Pursuit (this block)"
    : steering?.mode === "stanley"
      ? `Stanley  k=${fmt(steering.k)}  ε=${fmt(steering.softening)}  δmax=${fmt(steering.maxSteering)}  L=${fmt(steering.wheelbase)}`
      : steering?.mode === "pure_pursuit"
        ? "Pure Pursuit block"
        : "built-in pure pursuit (wire a Stanley block)";
  const speedText = speedPid
    ? `PID  Kp=${fmt(speedPid.kp)}  Ki=${fmt(speedPid.ki)}  Kd=${fmt(speedPid.kd)}  [${fmt(speedPid.outMin)}, ${fmt(speedPid.outMax)}]`
    : "open loop (wire a PID Controller)";
  const corrText = corrections.length
    ? corrections.map((c) => `${c.topic} (${c.pid ? `PID Kp=${fmt(c.pid.kp)}` : `P=${fmt(values.correctionGain)}`})`).join(", ")
    : "(none)";
  const limitText = speedLimits.map((s) => s.topic).join(", ") || "(none)";
  const stopText =
    [...stopSources.map((s) => s.topic), values.stopTopics].filter(Boolean).join(", ") || "(none)";

  return (
    <>
      <LabeledInput
        label={speedRef ? "Speed ref (from v_ref input)" : "Speed ref v_ref (m/s)"}
        type={speedRef ? "text" : "number"} step="0.05"
        value={speedRef ? refText : values.speed}
        onChange={onChange("speed")}
        inputProps={{ disabled: !!speedRef }}
      />
      <LabeledInput
        label={lookaheadIn != null ? "Lookahead (from input)" : "Lookahead (m)"}
        type="number" step="0.05"
        value={lookaheadIn != null ? lookaheadIn : values.lookahead}
        onChange={onChange("lookahead")}
        inputProps={{ disabled: lookaheadIn != null }}
      />
      <LabeledInput
        label={goalTolIn != null ? "Goal tolerance (from input)" : "Goal tolerance (m)"}
        type="number" step="0.05"
        value={goalTolIn != null ? goalTolIn : values.goalTolerance}
        onChange={onChange("goalTolerance")}
        inputProps={{ disabled: goalTolIn != null }}
      />
      <LabeledInput
        label="Correction gain (direct wires, rad per unit error)"
        type="number" step="0.05"
        value={values.correctionGain}
        onChange={onChange("correctionGain")}
      />
      <HintText>
        Wire Lane Detection / LIDAR Centering <code>error</code> into <code>correction</code>
        straight (uses this gain) or through a PID Controller (uses its gains). Flip the sign
        of the gain if the car moves away from the lane.
      </HintText>
      <LabeledInput
        label="Extra stop topics (std_msgs/Bool)"
        value={values.stopTopics}
        onChange={onChange("stopTopics")}
        placeholder="/stop, /stop_sign/detected"
      />
      <HintText>
        Any node publishing <code>True</code> on a stop topic halts the car — wire an
        Obstacle Detector into <code>stop</code> or publish to the topics above.
      </HintText>

      <pre className="rf-formula" style={{ textAlign: "left", whiteSpace: "pre-wrap", margin: 0 }}>
        {`steering : ${steeringText}\n` +
         `speed    : ${speedText}\n` +
         `v_ref    : ${refText}\n` +
         `correct  : ${corrText}\n` +
         `limit    : ${limitText}\n` +
         `stop     : ${stopText}`}
      </pre>
    </>
  );
}
