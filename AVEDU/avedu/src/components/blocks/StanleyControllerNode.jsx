// AVEDU/avedu/src/components/blocks/StanleyControllerNode.jsx

import React, { useEffect, useMemo, useRef, useState } from "react";
import { Position } from "@xyflow/react";
import {
  NodeCard,
  LabeledInput,
  FormulaBox,
  InfoBadge,
  HintText,
  HandleWithLabel,
} from "./components";

/**
 * StanleyControllerNode
 *
 * Steering-law block with no inputs of its own and two outputs:
 *   steering → a follower's `steering` input (SDCS Roadmap) → generated as ROS
 *              params, or a Controller Slot → Controller A/B Bench. The pose,
 *              path and the vehicle speed `v` used in the law come from the
 *              follower it is wired into (v is the MEASURED speed from /odom;
 *              the speed reference + PID are wired into the follower, not here).
 *   code     → ConvertToCode: standalone Stanley path follower, which uses the
 *              topics and cruise speed below.
 */

function safeStringify(value) {
  try {
    return JSON.stringify(value);
  } catch (error) {
    return "";
  }
}

function toNumber(value, fallback) {
  const number = Number(value);
  return Number.isFinite(number) ? number : fallback;
}

export default function StanleyControllerNode({ id, data }) {
  const lastPublishedSignatureRef = useRef("");

  const [nodeName, setNodeName] = useState(data?.nodeName || "stanley");
  const [odomTopic, setOdomTopic] = useState(data?.odomTopic || "/odom");
  const [pathTopic, setPathTopic] = useState(data?.pathTopic || "/planned_path");
  const [cmdVelTopic, setCmdVelTopic] = useState(data?.cmdVelTopic || "/cmd_vel");

  const [cruiseSpeed, setCruiseSpeed] = useState(data?.cruiseSpeed ?? "0.4");
  const [stanleyGain, setStanleyGain] = useState(data?.stanleyGain ?? "1.0");
  const [softeningTerm, setSofteningTerm] = useState(data?.softeningTerm ?? "0.1");
  const [wheelbase, setWheelbase] = useState(data?.wheelbase ?? "0.26");
  const [maxSteering, setMaxSteering] = useState(data?.maxSteering ?? "0.45");

  // Python -> .canvas sync updates node.data; keep mounted input state in sync.
  // Do not publish a graph patch from this effect (avoids write-back cycles).
  useEffect(() => {
    const fields = [
      [data?.odomTopic, setOdomTopic], [data?.pathTopic, setPathTopic],
      [data?.cmdVelTopic, setCmdVelTopic], [data?.cruiseSpeed, setCruiseSpeed],
      [data?.stanleyGain, setStanleyGain], [data?.softeningTerm, setSofteningTerm],
      [data?.wheelbase, setWheelbase], [data?.maxSteering, setMaxSteering],
    ];
    fields.forEach(([incoming, setter]) => {
      if (incoming !== undefined && incoming !== null) {
        setter((old) => String(old) === String(incoming) ? old : String(incoming));
      }
    });
  }, [data?.odomTopic, data?.pathTopic, data?.cmdVelTopic,
      data?.cruiseSpeed, data?.stanleyGain, data?.softeningTerm,
      data?.wheelbase, data?.maxSteering]);

  const controllerPayload = useMemo(() => {
    const config = {
      stanleyGain: toNumber(stanleyGain, 1.0),
      softeningTerm: Math.max(toNumber(softeningTerm, 0.1), 0.001),
      wheelbase: toNumber(wheelbase, 0.26),
      maxSteering: Math.abs(toNumber(maxSteering, 0.45)),
    };

    return {
      inputType: "stanleyController",
      outputType: "steeringLaw",
      controllerType: "Stanley",

      nodeId: id,
      nodeName,
      ...config,

      // Only the standalone `code` output reads these; `config` stays law-only.
      odomTopic,
      pathTopic,
      cmdVelTopic,
      cruiseSpeed: Math.max(toNumber(cruiseSpeed, 0.4), 0.001),

      formula:
        "delta = heading_error + atan2(k * cross_track_error, speed + softening_term)",

      config,

      value: {
        controllerId: id,
        controllerName: nodeName || "Stanley controller",
        controllerType: "Stanley",
        enabled: true,
        sourceNodeId: id,
        config,
      },
    };
  }, [id, nodeName, odomTopic, pathTopic, cmdVelTopic, cruiseSpeed,
      stanleyGain, softeningTerm, wheelbase, maxSteering]);

  useEffect(() => {
    const signature = safeStringify(controllerPayload);

    if (signature === lastPublishedSignatureRef.current) {
      return;
    }

    lastPublishedSignatureRef.current = signature;

    if (typeof data?.onChange === "function") {
      data.onChange(id, controllerPayload);
    }

    if (typeof data?.onNodeDataChange === "function") {
      data.onNodeDataChange(id, controllerPayload);
    }

    // Avoid including `data` as dependency to prevent BlockCanvas update loops.
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [id, controllerPayload]);

  return (
    <NodeCard
      title={<>&#8605; Stanley Controller</>}
      accent="green"
      size="md"
      className="stanley-controller-node"
      handles={
        <>
          {/* id stays "controller" so existing Controller Slot wiring keeps working. */}
          <HandleWithLabel
            type="source"
            position={Position.Right}
            id="controller"
            label="steering"
            top="30%"
            color="green"
            title="Wire into SDCS Roadmap 'steering' or a Controller Slot"
          />
          <HandleWithLabel
            type="source"
            position={Position.Right}
            id="code"
            label="code"
            top="60%"
            color="green"
            title="Standalone path follower → ConvertToCode"
          />
        </>
      }
    >
      <LabeledInput label="Node name" value={nodeName} onChange={setNodeName} placeholder="stanley" />

      <div className="rf-grid-2">
        <LabeledInput label="Gain k" type="number" step="0.1" value={stanleyGain} onChange={setStanleyGain} />
        <LabeledInput label="Softening ε (m/s)" type="number" step="0.05" value={softeningTerm} onChange={setSofteningTerm} />
      </div>
      <div className="rf-grid-2">
        <LabeledInput label="Max steering δ (rad)" type="number" step="0.05" value={maxSteering} onChange={setMaxSteering} />
        <LabeledInput label="Wheelbase L (m)" type="number" step="0.01" value={wheelbase} onChange={setWheelbase} />
      </div>

      <FormulaBox>δ = ψ<sub>e</sub> + atan2(k · e<sub>ct</sub>, v + ε) &nbsp;→&nbsp; ω = v · tan δ / L</FormulaBox>

      <HintText>
        <strong>steering</strong> out needs no inputs: pose, path and the speed <code>v</code> come
        from the follower this is wired into. Wire <code>v_ref</code> / PID into the follower, not here.
      </HintText>

      <HintText>
        <strong>code</strong> out: standalone follower, using the fields below.
      </HintText>

      <LabeledInput label="Odometry topic (pose in)" value={odomTopic} onChange={setOdomTopic} placeholder="/odom" />
      <LabeledInput label="Path topic (route in)" value={pathTopic} onChange={setPathTopic} placeholder="/planned_path" />
      <LabeledInput label="cmd_vel topic (drive out)" value={cmdVelTopic} onChange={setCmdVelTopic} placeholder="/cmd_vel" />
      <LabeledInput label="Cruise speed (m/s)" type="number" step="0.05" value={cruiseSpeed} onChange={setCruiseSpeed} />

      <InfoBadge size="xs">steering &rarr; SDCS Roadmap · or &rarr; Controller Slot (A/B Bench)</InfoBadge>
    </NodeCard>
  );
}
