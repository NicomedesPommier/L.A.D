import React, { useState } from "react";
import { Position } from "@xyflow/react";
import NodeCard from "./NodeCard";
import LabeledInput from "./LabeledInput";
import LabeledSelect from "./LabeledSelect";
import HintText from "./HintText";
import InfoBadge from "./InfoBadge";
import HandleWithLabel from "../HandleWithLabel";
import useNotifier from "./useNotifier";

/**
 * Builds a "signal source" block: a ROS node whose outputs are signals a
 * follower consumes (steering error, speed limit, stop). Every such block has
 * the same shape — editable fields, one source handle per signal, and a
 * `code` handle for ConvertToCode — so new sensors/AI nodes are just a config:
 *
 *   export default makeSignalNode({
 *     type: "lidarCentering", title: "LIDAR Centering", accent: "blue",
 *     fields:  [{ key: "scanTopic", label: "Scan topic", def: "/scan" }, ...],
 *     outputs: [{ id: "error", label: "error", color: "blue", title: "..." }],
 *     hint: "...", info: (v) => <>...</>,
 *   });
 *
 * Field types: "text" (default), "number", "bool" (yes/no select),
 * "select" (with `options: [{ value, label }]`).
 */
const BOOL_OPTIONS = [
  { value: "true", label: "yes" },
  { value: "false", label: "no" },
];

export default function makeSignalNode({ type, title, accent, fields, outputs, hint, info }) {
  function SignalNode({ id, data }) {
    const [values, setValues] = useState(() =>
      Object.fromEntries(fields.map((f) => [f.key, data[f.key] ?? f.def]))
    );

    const notify = useNotifier(id, data, () => ({ inputType: type, ...values }));

    const set = (key) => (v) => {
      setValues((prev) => ({ ...prev, [key]: v }));
      notify({ [key]: v });
    };

    const step = 100 / (outputs.length + 2);
    return (
      <NodeCard
        title={title}
        accent={accent}
        size="md"
        handles={
          <>
            {outputs.map((o, i) => (
              <HandleWithLabel
                key={o.id}
                type="source"
                position={Position.Right}
                id={o.id}
                label={o.label}
                title={o.title}
                color={o.color}
                top={`${step * (i + 1)}%`}
              />
            ))}
            <HandleWithLabel type="source" position={Position.Right} id="out" label="code"
              top={`${step * (outputs.length + 1)}%`} color={accent} title="Generated node → ConvertToCode" />
          </>
        }
      >
        {hint && <HintText>{hint}</HintText>}
        {fields.map((f) =>
          f.type === "bool" ? (
            <LabeledSelect
              key={f.key}
              label={f.label}
              value={String(values[f.key])}
              onChange={(v) => set(f.key)(v === "true")}
              options={BOOL_OPTIONS}
            />
          ) : f.type === "select" ? (
            <LabeledSelect
              key={f.key}
              label={f.label}
              value={String(values[f.key])}
              onChange={set(f.key)}
              options={f.options}
            />
          ) : (
            <LabeledInput
              key={f.key}
              label={f.label}
              type={f.type === "number" ? "number" : "text"}
              step={f.step}
              value={values[f.key]}
              onChange={set(f.key)}
              placeholder={f.type === "number" ? undefined : String(f.def)}
            />
          )
        )}
        {info && <InfoBadge size="xs">{info(values, data)}</InfoBadge>}
      </NodeCard>
    );
  }
  SignalNode.displayName = `${type}Node`;
  return SignalNode;
}

// Default data for a signal block (used by defaultDataFor).
export function signalNodeDefaults(type, fields) {
  return { inputType: type, ...Object.fromEntries(fields.map((f) => [f.key, f.def])) };
}
