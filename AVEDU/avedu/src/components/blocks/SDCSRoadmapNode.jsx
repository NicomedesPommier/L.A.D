import React, { useState } from "react";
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
import roadmapImg from "./sdcs_roadmap_nodes.png";

export default function SDCSRoadmapNode({ id, data }) {
  const [nodeName,      setNodeName]      = useState(data.nodeName      ?? "sdcs_roadmap");
  const [nodeSequence,  setNodeSequence]  = useState(data.nodeSequence  ?? "10, 4, 20, 10");
  const [speed,         setSpeed]         = useState(data.speed         ?? 0.4);
  const [lookahead,     setLookahead]     = useState(data.lookahead     ?? 0.5);
  const [goalTolerance, setGoalTolerance] = useState(data.goalTolerance ?? 0.25);
  const [stopTopics,    setStopTopics]    = useState(data.stopTopics    ?? "/stop");
  const [correctionGain, setCorrectionGain] = useState(data.correctionGain ?? 0.3);
  const [showMap, setShowMap] = useState(true);

  // Blocks wired into the left-side inputs (Stanley, PID, setpoints, stop...).
  const inputs = useFollowerInputs(id);

  const notify = useNotifier(id, data, () => ({
    inputType: "sdcsRoadmap",
    nodeName, nodeSequence, speed, lookahead, goalTolerance, stopTopics, correctionGain,
  }));

  const onChange = (setter, key) => (v) => {
    setter(v);
    notify({ [key]: v });
  };

  const setters = { speed: setSpeed, lookahead: setLookahead, goalTolerance: setGoalTolerance, stopTopics: setStopTopics, correctionGain: setCorrectionGain };
  const onFieldChange = (key) => onChange(setters[key], key);

  return (
    <NodeCard
      title={<>&#128506; SDCS Roadmap</>}
      accent="green"
      size="md"
      handles={
        <>
          <FollowerHandles />
          <HandleWithLabel type="source" position={Position.Right} id="out" label="code" top="50%" color="green" />
        </>
      }
    >
      <LabeledInput label="Node name"      value={nodeName}     onChange={onChange(setNodeName,     "nodeName")}     placeholder="sdcs_roadmap" />
      <LabeledInput
        label="Node sequence (right-hand map)"
        value={nodeSequence}
        onChange={onChange(setNodeSequence, "nodeSequence")}
        placeholder="10, 4, 20, 10"
      />
      <HintText>Route through SDCS graph nodes 0–23 (the red-numbered points). The car drives the real curved roads between them.</HintText>

      <button
        type="button"
        className="rf-chip"
        onClick={() => setShowMap((v) => !v)}
        style={{ cursor: "pointer", fontSize: 11, padding: "3px 8px" }}
      >
        {showMap ? "▾ Hide node map" : "▸ Show node map"}
      </button>
      {showMap && (
        <div style={{ marginTop: 4 }}>
          <img
            src={roadmapImg}
            alt="SDCS right-hand-traffic roadmap — numbered nodes 0–23"
            style={{ width: "100%", borderRadius: 6, display: "block", background: "#fff" }}
            className="nodrag"
            draggable={false}
          />
          <HintText>Pick node numbers from this map for your sequence above.</HintText>
        </div>
      )}

      <FollowerFields
        inputs={inputs}
        values={{ speed, lookahead, goalTolerance, stopTopics, correctionGain }}
        onChange={onFieldChange}
      />

      <InfoBadge size="xs">
        Use with the SDCS Cityscape map. Connect &rarr; ConvertToCode. Stanley / PID / setpoints
        set this node's parameters; stop + Constant Float run as their own nodes (launch them together).
      </InfoBadge>
    </NodeCard>
  );
}
