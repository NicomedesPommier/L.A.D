import React, { useEffect, useState } from "react";
import { Position } from "@xyflow/react";
import {
  NodeCard,
  LabeledInput,
  InfoBadge,
  HintText,
  HandleWithLabel,
  FollowerHandles,
  FollowerFields,
  useFollowerInputs,
  useNotifier,
} from "./components";

/**
 * Pure Pursuit — two outputs:
 *   steering → a follower's `steering` input (SDCS Roadmap); only lookahead is used.
 *   code     → ConvertToCode: standalone follower of a nav_msgs/Path
 *              (Map Creator waypoints), with the same speed / v_ref / goal /
 *              stop inputs as every follower block.
 */
export default function PurePursuitNode({ id, data }) {
  const [nodeName,      setNodeName]      = useState(data.nodeName      ?? "pure_pursuit");
  const [odomTopic,     setOdomTopic]     = useState(data.odomTopic     ?? "/odom");
  const [pathTopic,     setPathTopic]     = useState(data.pathTopic     ?? "/planned_path");
  const [cmdVelTopic,   setCmdVelTopic]   = useState(data.cmdVelTopic   ?? "/cmd_vel");
  const [speed,         setSpeed]         = useState(data.speed         ?? 0.4);
  const [lookahead,     setLookahead]     = useState(data.lookahead     ?? 0.6);
  const [goalTolerance, setGoalTolerance] = useState(data.goalTolerance ?? 0.25);
  const [stopTopics,    setStopTopics]    = useState(data.stopTopics    ?? "/stop");
  const [correctionGain, setCorrectionGain] = useState(data.correctionGain ?? 0.3);

  const inputs = useFollowerInputs(id);

  // Python -> .canvas sync changes node.data after saving a linked .py.
  // Local React state must follow those external changes on an already-mounted block.
  // This effect deliberately does NOT call notify(), avoiding a write-back loop.
  useEffect(() => {
    if (data.nodeName !== undefined) setNodeName(data.nodeName);
    if (data.odomTopic !== undefined) setOdomTopic(data.odomTopic);
    if (data.pathTopic !== undefined) setPathTopic(data.pathTopic);
    if (data.cmdVelTopic !== undefined) setCmdVelTopic(data.cmdVelTopic);
    if (data.speed !== undefined) setSpeed(data.speed);
    if (data.lookahead !== undefined) setLookahead(data.lookahead);
    if (data.goalTolerance !== undefined) setGoalTolerance(data.goalTolerance);
  }, [data.nodeName, data.odomTopic, data.pathTopic, data.cmdVelTopic,
      data.speed, data.lookahead, data.goalTolerance]);

  const notify = useNotifier(id, data, () => ({
    inputType: "purePursuit",
    outputType: "steeringLaw",
    controllerType: "Pure Pursuit",
    nodeName, odomTopic, pathTopic, cmdVelTopic, speed, lookahead, goalTolerance, stopTopics, correctionGain,
  }));

  const onChange = (setter, key) => (v) => {
    setter(v);
    notify({ [key]: v });
  };

  const setters = { speed: setSpeed, lookahead: setLookahead, goalTolerance: setGoalTolerance, stopTopics: setStopTopics, correctionGain: setCorrectionGain };
  const onFieldChange = (key) => onChange(setters[key], key);

  return (
    <NodeCard
      title={<>&#9719; Pure Pursuit</>}
      accent="green"
      size="md"
      handles={
        <>
          {/* This block IS the steering law — no steering input. */}
          <FollowerHandles exclude={["steering"]} />
          <HandleWithLabel type="source" position={Position.Right} id="steering" label="steering" top="30%" color="green"
            title="Wire into a follower's steering input (e.g. SDCS Roadmap)" />
          <HandleWithLabel type="source" position={Position.Right} id="out" label="code" top="60%" color="green"
            title="Standalone path follower → ConvertToCode" />
        </>
      }
    >
      <HintText>
        <strong>steering</strong> out: plug into SDCS Roadmap (uses the lookahead).{" "}
        <strong>code</strong> out: standalone follower of the path on the topic below.
      </HintText>

      <LabeledInput label="Node name"                value={nodeName}    onChange={onChange(setNodeName,    "nodeName")}    placeholder="pure_pursuit" />
      <LabeledInput label="Odometry topic (pose in)" value={odomTopic}   onChange={onChange(setOdomTopic,   "odomTopic")}   placeholder="/odom" />
      <LabeledInput label="Path topic (route in)"    value={pathTopic}   onChange={onChange(setPathTopic,   "pathTopic")}   placeholder="/planned_path" />
      <LabeledInput label="cmd_vel topic (drive out)" value={cmdVelTopic} onChange={onChange(setCmdVelTopic, "cmdVelTopic")} placeholder="/cmd_vel" />

      <FollowerFields
        inputs={inputs}
        values={{ speed, lookahead, goalTolerance, stopTopics, correctionGain }}
        onChange={onFieldChange}
        ownLookahead
      />

      <InfoBadge size="xs">
        ω = v · 2·y<sub>L</sub> / L<sub>d</sub>². Drive a route drawn in Map Creator &rarr; ConvertToCode
      </InfoBadge>
    </NodeCard>
  );
}
