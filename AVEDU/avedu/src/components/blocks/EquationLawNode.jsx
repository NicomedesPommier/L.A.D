// EquationLawNode.jsx — "Equation Law": a general control-law block.
//
// Inputs (topics → variables) → the law, typed as math → outputs (variables →
// topics). Every unknown name in the law becomes a live parameter slider. The
// preview plots one output against one input with the other inputs held at
// test values, so you see the law's shape before the car moves.
// Generator: ros2-helpers/equation_law.js · language: ros2-helpers/equation_math.js

import React, { useMemo, useRef, useState } from "react";
import { Position } from "@xyflow/react";
import { NodeCard, HintText, InfoBadge, HandleWithLabel, useNotifier } from "./components";
import {
  INPUT_KINDS, OUTPUT_TYPES, SCAN_REDUCERS, EQUATION_PRESETS, DEFAULT_PARAM,
  presetData, newSource, newId, checkEquationLaw,
} from "./ros2-helpers/equation_law";
import { evaluate, prettyStatement, FUNCTIONS, CONSTANTS } from "./ros2-helpers/equation_math";

// ── small inputs ─────────────────────────────────────────────────────────────
const S = {
  input: { width: "100%", minWidth: 0, boxSizing: "border-box", fontSize: "0.78rem", padding: "2px 4px" },
  row: { display: "flex", gap: 4, alignItems: "center" },
  section: { borderTop: "1px solid var(--rf-accent-border, #444)", paddingTop: 6, marginTop: 4 },
  head: { display: "flex", justifyContent: "space-between", alignItems: "center", fontSize: "0.72rem",
          textTransform: "uppercase", letterSpacing: "0.05em", color: "var(--rf-accent, #c9f)", marginBottom: 4 },
  btn: { fontSize: "0.72rem", padding: "1px 6px", cursor: "pointer", background: "transparent",
         color: "var(--rf-accent, #c9f)", border: "1px solid var(--rf-accent-border, #555)", borderRadius: 4 },
  chip: { fontSize: "0.7rem", padding: "0 5px", borderRadius: 8, cursor: "pointer", fontFamily: "monospace",
          border: "1px solid var(--rf-accent-border, #555)", background: "var(--rf-accent-bg, #111)", color: "inherit" },
  mono: { fontFamily: "monospace" },
  err: { color: "#ff7b7b", fontSize: "0.74rem" },
  warn: { color: "#ffb347", fontSize: "0.74rem" },
};

function Text({ value, onChange, placeholder, style }) {
  return <input className="rf-input nodrag" style={{ ...S.input, ...style }} value={value ?? ""}
    placeholder={placeholder} onChange={(e) => onChange(e.target.value)} />;
}

// Number field that tolerates in-progress text ("", "-", "0.").
function Num({ value, onChange, style, placeholder, allowBlank = false, step = "any" }) {
  const [draft, setDraft] = useState(null);
  return (
    <input className="rf-input nodrag" type="number" step={step} placeholder={placeholder}
      style={{ ...S.input, ...style }}
      value={draft ?? (value ?? "")}
      onChange={(e) => {
        const raw = e.target.value;
        setDraft(raw);
        if (raw === "" && allowBlank) onChange("");
        const v = parseFloat(raw);
        if (Number.isFinite(v)) onChange(v);
      }}
      onBlur={() => setDraft(null)} />
  );
}

function Select({ value, onChange, options, style }) {
  return (
    <select className="rf-input nodrag" style={{ ...S.input, ...style }} value={value} onChange={(e) => onChange(e.target.value)}>
      {options.map((o) => {
        const opt = typeof o === "string" ? { value: o, label: o } : o;
        return <option key={opt.value} value={opt.value}>{opt.label}</option>;
      })}
    </select>
  );
}

const fmt = (v) => (!Number.isFinite(v) ? String(v) : Math.abs(v) >= 100 || v === 0 ? v.toFixed(0) : v.toPrecision(3));

// ── preview plot ─────────────────────────────────────────────────────────────
function PreviewPlot({ statements, env, xName, lo, hi, yName, output }) {
  const W = 340, H = 130, PAD = 6;
  const pts = useMemo(() => {
    const out = [];
    if (!xName || !yName || !(hi > lo)) return out;
    for (let k = 0; k <= 80; k++) {
      const x = lo + ((hi - lo) * k) / 80;
      let y = NaN;
      try { y = evaluate(statements, { ...env, [xName]: x })[yName]; } catch (_) { /* NaN */ }
      out.push([x, typeof y === "number" ? y : Number(y)]);
    }
    return out;
  }, [statements, env, xName, lo, hi, yName]);

  const omin = output && output.min !== "" && Number.isFinite(parseFloat(output.min)) ? parseFloat(output.min) : null;
  const omax = output && output.max !== "" && Number.isFinite(parseFloat(output.max)) ? parseFloat(output.max) : null;
  const finite = pts.filter(([, y]) => Number.isFinite(y)).map(([, y]) => y);
  if (!finite.length) return <HintText tone="warn">Nothing to plot — the output isn't a finite number over this range.</HintText>;

  let yLo = Math.min(...finite, omin ?? Infinity, 0);
  let yHi = Math.max(...finite, omax ?? -Infinity, 0);
  // Keep the axes readable when the raw curve shoots far past the limits.
  if (omin !== null && omax !== null) {
    const span = omax - omin || 1;
    yLo = Math.max(yLo, omin - span);
    yHi = Math.min(yHi, omax + span);
  }
  if (yHi - yLo < 1e-9) { yHi += 1; yLo -= 1; }
  const sx = (x) => PAD + ((x - lo) / (hi - lo)) * (W - 2 * PAD);
  const sy = (y) => H - PAD - ((Math.min(Math.max(y, yLo), yHi) - yLo) / (yHi - yLo)) * (H - 2 * PAD);
  const clampY = (y) => Math.min(omax ?? Infinity, Math.max(omin ?? -Infinity, y));
  const path = (f) => {
    let d = "", pen = false;
    for (const [x, y] of pts) {
      const yy = f(y);
      if (!Number.isFinite(yy)) { pen = false; continue; }
      d += `${pen ? "L" : "M"}${sx(x).toFixed(1)},${sy(yy).toFixed(1)}`;
      pen = true;
    }
    return d;
  };
  const accent = "var(--rf-accent, #c9f)";
  return (
    <div>
      <svg viewBox={`0 0 ${W} ${H}`} width="100%" style={{ background: "rgba(0,0,0,0.25)", borderRadius: 4, display: "block" }}>
        {lo < 0 && hi > 0 && <line x1={sx(0)} x2={sx(0)} y1={PAD} y2={H - PAD} stroke="#666" strokeWidth="0.6" />}
        {yLo < 0 && yHi > 0 && <line x1={PAD} x2={W - PAD} y1={sy(0)} y2={sy(0)} stroke="#666" strokeWidth="0.6" />}
        {[omin, omax].filter((v) => v !== null).map((v) => (
          <line key={v} x1={PAD} x2={W - PAD} y1={sy(v)} y2={sy(v)} stroke="#ff7b7b" strokeWidth="0.8" strokeDasharray="4 3" />
        ))}
        <path d={path((y) => y)} fill="none" stroke={accent} strokeOpacity="0.35" strokeWidth="1.2" />
        <path d={path(clampY)} fill="none" stroke={accent} strokeWidth="2" />
        <text x={W - PAD} y={H - PAD - 2} fill="#aaa" fontSize="9" textAnchor="end">{xName} →</text>
        <text x={PAD + 2} y={PAD + 8} fill="#aaa" fontSize="9">{yName} ∈ [{fmt(yLo)}, {fmt(yHi)}]</text>
      </svg>
      <HintText>
        Bold: what's published (clamped, dashed limits). Faint: the raw law. Static shape — integral/deriv count as 0, filters pass through.
      </HintText>
    </div>
  );
}

// ── the block ────────────────────────────────────────────────────────────────
export default function EquationLawNode({ id, data }) {
  const [st, setSt] = useState(() => {
    const base = presetData(data.preset || "steering");
    const keys = ["preset", "nodeName", "rateHz", "timeout", "inputs", "equations", "outputs", "params", "preview", "testValues"];
    return Object.fromEntries(keys.map((k) => [k, data[k] ?? base[k]]));
  });
  const stRef = useRef(st);
  stRef.current = st;
  const notify = useNotifier(id, data, () => ({ inputType: "equationLaw", ...stRef.current }));
  const update = (patch) => {
    const next = { ...stRef.current, ...(typeof patch === "function" ? patch(stRef.current) : patch) };
    stRef.current = next;
    setSt(next);
    notify(next);
  };

  const editorRef = useRef(null);
  const [showTest, setShowTest] = useState(false);
  const [showHelp, setShowHelp] = useState(false);

  const check = useMemo(
    () => checkEquationLaw({ ...st, isQCarMode: data.isQCarMode }),
    [st, data.isQCarMode]
  );
  const { analysis, inputVars } = check;
  const lineErrors = check.errors.filter((e) => /^line \d+:/.test(e));
  const otherErrors = check.errors.filter((e) => !/^line \d+:/.test(e));

  const paramCfg = (name) => ({ ...DEFAULT_PARAM, ...(st.params?.[name] || {}) });
  const setParam = (name, patch) => update((s) => ({ params: { ...s.params, [name]: { ...paramCfg(name), ...patch } } }));

  // Preview environment: test values for inputs + current parameter values.
  const env = useMemo(() => {
    const e = {};
    inputVars.forEach((v) => { e[v.name] = Number(st.testValues?.[v.name] ?? 0); });
    analysis.params.forEach((p) => { e[p] = Number(paramCfg(p).value); });
    return e;
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [inputVars, analysis.params, st.testValues, st.params]);

  const insert = (text) => {
    const el = editorRef.current;
    const src = st.equations || "";
    const a = el ? el.selectionStart : src.length;
    const b = el ? el.selectionEnd : src.length;
    update({ equations: src.slice(0, a) + text + src.slice(b) });
    requestAnimationFrame(() => { if (el) { el.focus(); el.selectionStart = el.selectionEnd = a + text.length; } });
  };

  const setSource = (i, patch) => update((s) => ({ inputs: s.inputs.map((src, j) => (j === i ? { ...src, ...patch } : src)) }));
  const setOutput = (i, patch) => update((s) => ({ outputs: s.outputs.map((o, j) => (j === i ? { ...o, ...patch } : o)) }));

  const loadPreset = (key) => {
    if (!key) return;
    if (!window.confirm(`Replace this block's inputs, law and outputs with the "${EQUATION_PRESETS[key].label}" preset?`)) return;
    update(presetData(key));
  };

  const pv = st.preview || {};
  const previewOut = st.outputs.find((o) => o.name === pv.y);
  const lines = (st.equations || "").split("\n").length;
  const twist = st.outputs.some((o) => String(o.type).startsWith("Twist"));

  return (
    <NodeCard
      title={<>∑ Equation Law <span style={{ opacity: 0.6, fontWeight: 400 }}>· {st.nodeName}</span></>}
      accent="purple"
      size="xl"
      handles={
        <HandleWithLabel type="source" position={Position.Right} id="out" label="code" color="purple"
          title="Generated node → ConvertToCode" />
      }
    >
      <div style={{ width: 400, display: "flex", flexDirection: "column", gap: 4 }}>
        <HintText>
          Pick inputs, type your control law as math, send results to topics. Unknown names become live parameters.
        </HintText>

        <div style={S.row}>
          <Select value="" onChange={loadPreset}
            options={[{ value: "", label: "Load a preset…" }, ...Object.entries(EQUATION_PRESETS).map(([k, p]) => ({ value: k, label: p.label }))]} />
        </div>
        <div style={S.row}>
          <span style={{ fontSize: "0.72rem", whiteSpace: "nowrap" }}>node</span>
          <Text value={st.nodeName} onChange={(v) => update({ nodeName: v })} style={{ flex: 2 }} />
          <span style={{ fontSize: "0.72rem" }}>Hz</span>
          <Num value={st.rateHz} onChange={(v) => update({ rateHz: v })} style={{ width: 48 }} />
          <span style={{ fontSize: "0.72rem", whiteSpace: "nowrap" }} title="A required input older than this → safe outputs">timeout s</span>
          <Num value={st.timeout} onChange={(v) => update({ timeout: v })} style={{ width: 48 }} />
        </div>

        {/* ── inputs ── */}
        <div style={S.section}>
          <div style={S.head}>
            <span>Inputs → variables</span>
            <Select value="" style={{ width: 130 }} onChange={(k) => k && update((s) => ({ inputs: [...s.inputs, newSource(k)] }))}
              options={[{ value: "", label: "+ add input" }, ...Object.entries(INPUT_KINDS).map(([k, v]) => ({ value: k, label: v.label }))]} />
          </div>
          {st.inputs.map((src, i) => (
            <div key={src.id || i} style={{ marginBottom: 6 }}>
              <div style={S.row}>
                <span style={{ fontSize: "0.7rem", opacity: 0.7, width: 92, flexShrink: 0 }}>{INPUT_KINDS[src.kind]?.label.split(" (")[0]}</span>
                <Text value={src.topic} onChange={(v) => setSource(i, { topic: v })} placeholder="/topic" style={{ flex: 1 }} />
                <label style={{ fontSize: "0.68rem", display: "flex", alignItems: "center", gap: 2 }}
                  title="Required: if it goes quiet for longer than the timeout, the outputs go to their safe values">
                  <input type="checkbox" className="nodrag" checked={src.required !== false} onChange={(e) => setSource(i, { required: e.target.checked })} />req
                </label>
                <button style={S.btn} className="nodrag" title="Remove input"
                  onClick={() => update((s) => ({ inputs: s.inputs.filter((_, j) => j !== i) }))}>×</button>
              </div>
              <div style={{ ...S.row, marginTop: 2, paddingLeft: 96 }}>
                {(src.kind === "float" || src.kind === "bool") && (<>
                  <span style={{ fontSize: "0.7rem" }}>as</span>
                  <Text value={src.name} onChange={(v) => setSource(i, { name: v })} style={{ width: 90, ...S.mono }} />
                </>)}
                {["tracking", "odom", "scan", "json"].includes(src.kind) && (<>
                  <span style={{ fontSize: "0.7rem" }} title="Put in front of every variable name, e.g. lead_ → lead_x">prefix</span>
                  <Text value={src.prefix} onChange={(v) => setSource(i, { prefix: v })} style={{ width: 60, ...S.mono }} placeholder="none" />
                </>)}
                {src.kind === "json" && (<>
                  <span style={{ fontSize: "0.7rem" }}>fields</span>
                  <Text value={src.fields} onChange={(v) => setSource(i, { fields: v })} style={{ flex: 1, ...S.mono }} placeholder="offset, heading" />
                </>)}
              </div>
              {src.kind === "scan" && (
                <div style={{ paddingLeft: 96, marginTop: 2 }}>
                  {(src.sectors || []).map((sec, k) => {
                    const setSec = (patch) => setSource(i, { sectors: src.sectors.map((x, j) => (j === k ? { ...x, ...patch } : x)) });
                    return (
                      <div key={k} style={{ ...S.row, marginBottom: 2 }}>
                        <Text value={sec.name} onChange={(v) => setSec({ name: v })} style={{ width: 62, ...S.mono }} />
                        <Num value={sec.from} onChange={(v) => setSec({ from: v })} style={{ width: 50 }} />
                        <span style={{ fontSize: "0.7rem" }}>…</span>
                        <Num value={sec.to} onChange={(v) => setSec({ to: v })} style={{ width: 50 }} />
                        <span style={{ fontSize: "0.7rem" }}>°</span>
                        <Select value={sec.reduce || "min"} onChange={(v) => setSec({ reduce: v })} options={SCAN_REDUCERS} style={{ width: 58 }} />
                        <button style={S.btn} className="nodrag" onClick={() => setSource(i, { sectors: src.sectors.filter((_, j) => j !== k) })}>×</button>
                      </div>
                    );
                  })}
                  <button style={S.btn} className="nodrag"
                    onClick={() => setSource(i, { sectors: [...(src.sectors || []), { name: `sector${(src.sectors || []).length + 1}`, from: -10, to: 10, reduce: "min" }] })}>
                    + sector
                  </button>
                  <span style={{ fontSize: "0.68rem", opacity: 0.7, marginLeft: 6 }}>0° ahead · +90° left · −90° right</span>
                </div>
              )}
            </div>
          ))}
          <div style={{ display: "flex", flexWrap: "wrap", gap: 3 }}>
            {inputVars.map((v) => (
              <button key={v.name} className="nodrag" style={{ ...S.chip, opacity: analysis.inputsUsed.includes(v.name) ? 1 : 0.55 }}
                title={`${v.doc} — click to insert`} onClick={() => insert(v.name)}>{v.name}</button>
            ))}
          </div>
        </div>

        {/* ── law ── */}
        <div style={S.section}>
          <div style={S.head}>
            <span>Law (one line per step, top to bottom)</span>
            <button style={S.btn} className="nodrag" onClick={() => setShowHelp((h) => !h)}>{showHelp ? "hide" : "functions"}</button>
          </div>
          {showHelp && (
            <div style={{ display: "flex", flexWrap: "wrap", gap: 3, marginBottom: 4 }}>
              {Object.entries(FUNCTIONS).map(([name, f]) => (
                <button key={name} className="nodrag" style={{ ...S.chip, borderColor: f.stateful ? "#7df9aa" : undefined }}
                  title={f.doc} onClick={() => insert(`${name}(`)}>{name}()</button>
              ))}
              {Object.entries(CONSTANTS).map(([name, c]) => (
                <button key={name} className="nodrag" style={S.chip} title={c.doc} onClick={() => insert(name)}>{name}</button>
              ))}
              <HintText>Operators: + − * / ^ %, &lt; &gt; == and or not. Green = has memory (integral, deriv, filters). <code>#</code> starts a comment.</HintText>
            </div>
          )}
          <textarea
            ref={editorRef}
            className="rf-input nodrag nowheel"
            spellCheck={false}
            rows={Math.max(4, lines + 1)}
            style={{ ...S.input, ...S.mono, fontSize: "0.8rem", lineHeight: 1.45, resize: "vertical", whiteSpace: "pre" }}
            value={st.equations}
            onChange={(e) => update({ equations: e.target.value })}
          />
          {lineErrors.map((e) => <div key={e} style={S.err}>✗ {e}</div>)}
          {analysis.statements.length > 0 && lineErrors.length === 0 && (
            <div className="rf-formula" style={{ fontSize: "0.8rem", lineHeight: 1.5 }}>
              {analysis.statements.map((s, k) => <div key={k}>{prettyStatement(s)}</div>)}
            </div>
          )}
        </div>

        {/* ── parameters ── */}
        {analysis.params.length > 0 && (
          <div style={S.section}>
            <div style={S.head}><span>Parameters (live while running)</span><span style={{ opacity: 0.6 }}>min · max</span></div>
            {analysis.params.map((p) => {
              const c = paramCfg(p);
              const lo = Number(c.min), hi = Number(c.max);
              return (
                <div key={p} style={{ ...S.row, marginBottom: 2 }}>
                  <code style={{ width: 70, overflow: "hidden", textOverflow: "ellipsis", flexShrink: 0 }} title={p}>{p}</code>
                  <input type="range" className="rf-range nodrag" style={{ flex: 1 }}
                    min={lo} max={hi > lo ? hi : lo + 1} step={(hi - lo) / 200 || 0.01} value={Number(c.value)}
                    onChange={(e) => setParam(p, { value: parseFloat(e.target.value) })} />
                  <Num value={c.value} onChange={(v) => setParam(p, { value: v })} style={{ width: 56 }} />
                  <Num value={c.min} onChange={(v) => setParam(p, { min: v })} style={{ width: 40, opacity: 0.7 }} />
                  <Num value={c.max} onChange={(v) => setParam(p, { max: v })} style={{ width: 40, opacity: 0.7 }} />
                </div>
              );
            })}
          </div>
        )}

        {/* ── outputs ── */}
        <div style={S.section}>
          <div style={S.head}>
            <span>Outputs → topics</span>
            <button style={S.btn} className="nodrag" onClick={() => update((s) => ({
              outputs: [...s.outputs, { id: newId("out"), name: analysis.locals[analysis.locals.length - 1] || "", type: "Float32", topic: "/my_output", min: "", max: "", safe: 0 }],
            }))}>+ output</button>
          </div>
          <div style={{ ...S.row, fontSize: "0.66rem", opacity: 0.6 }}>
            <span style={{ width: 70 }}>variable</span><span style={{ width: 92 }}>type</span><span style={{ flex: 1 }}>topic</span>
            <span style={{ width: 40 }}>min</span><span style={{ width: 40 }}>max</span><span style={{ width: 40 }} title="Published while waiting for inputs or after a math error">safe</span><span style={{ width: 20 }} />
          </div>
          {st.outputs.map((o, i) => (
            <div key={o.id || i} style={{ ...S.row, marginBottom: 2 }}>
              <Select value={o.name} onChange={(v) => setOutput(i, { name: v })} style={{ width: 70, ...S.mono }}
                options={[...new Set([o.name, ...analysis.locals])].filter((x) => x !== undefined).map((x) => ({ value: x, label: x || "—" }))} />
              <Select value={o.type} onChange={(v) => setOutput(i, { type: v })} options={OUTPUT_TYPES} style={{ width: 92 }} />
              <Text value={o.topic} onChange={(v) => setOutput(i, { topic: v })} style={{ flex: 1 }} />
              <Num value={o.min} allowBlank placeholder="−∞" onChange={(v) => setOutput(i, { min: v })} style={{ width: 40 }} />
              <Num value={o.max} allowBlank placeholder="∞" onChange={(v) => setOutput(i, { max: v })} style={{ width: 40 }} />
              <Num value={o.safe} onChange={(v) => setOutput(i, { safe: v })} style={{ width: 40 }} />
              <button style={S.btn} className="nodrag" onClick={() => update((s) => ({ outputs: s.outputs.filter((_, j) => j !== i) }))}>×</button>
            </div>
          ))}
        </div>

        {/* ── preview ── */}
        {analysis.statements.length > 0 && check.errors.length === 0 && (
          <div style={S.section}>
            <div style={S.head}>
              <span>Preview</span>
              <button style={S.btn} className="nodrag" onClick={() => setShowTest((v) => !v)}>{showTest ? "hide test values" : "test values"}</button>
            </div>
            <div style={{ ...S.row, marginBottom: 4 }}>
              <Select value={pv.y || ""} onChange={(v) => update((s) => ({ preview: { ...s.preview, y: v } }))}
                options={[{ value: "", label: "output…" }, ...analysis.locals]} style={{ width: 80, ...S.mono }} />
              <span style={{ fontSize: "0.72rem" }}>vs</span>
              <Select value={pv.x || ""} onChange={(v) => update((s) => ({ preview: { ...s.preview, x: v } }))}
                options={[{ value: "", label: "input…" }, ...inputVars.map((v) => v.name)]} style={{ flex: 1, ...S.mono }} />
              <Num value={pv.lo} onChange={(v) => update((s) => ({ preview: { ...s.preview, lo: v } }))} style={{ width: 50 }} />
              <span style={{ fontSize: "0.72rem" }}>…</span>
              <Num value={pv.hi} onChange={(v) => update((s) => ({ preview: { ...s.preview, hi: v } }))} style={{ width: 50 }} />
            </div>
            {showTest && (
              <div style={{ display: "grid", gridTemplateColumns: "1fr 1fr", gap: "2px 8px", marginBottom: 4 }}>
                {inputVars.filter((v) => analysis.inputsUsed.includes(v.name) && v.name !== pv.x).map((v) => (
                  <div key={v.name} style={S.row} title={v.doc}>
                    <code style={{ fontSize: "0.72rem", flex: 1, overflow: "hidden", textOverflow: "ellipsis" }}>{v.name}</code>
                    <Num value={st.testValues?.[v.name] ?? 0} style={{ width: 60 }}
                      onChange={(x) => update((s) => ({ testValues: { ...s.testValues, [v.name]: x } }))} />
                  </div>
                ))}
              </div>
            )}
            <PreviewPlot statements={analysis.statements} env={env} xName={pv.x} lo={Number(pv.lo)} hi={Number(pv.hi)}
              yName={pv.y} output={previewOut} />
          </div>
        )}

        {otherErrors.map((e) => <div key={e} style={S.err}>✗ {e}</div>)}
        {check.warnings.map((w) => <div key={w} style={S.warn}>⚠ {w}</div>)}

        <InfoBadge size="xs">
          {st.inputs.map((s) => s.topic).join(" + ") || "no inputs"} → law → {st.outputs.map((o) => `${o.name}→${o.topic}`).join(", ") || "no outputs"}
          {" "}· debug: <code>/{st.nodeName}/debug</code>
          {!twist && st.outputs.some((o) => /steer_cmd|speed_cmd/.test(o.topic)) && <> · pair with the Vehicle Interface</>}
        </InfoBadge>
      </div>
    </NodeCard>
  );
}
