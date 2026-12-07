// Shared utilities for ROS2 code generators.

export function pascalCase(name) {
  return String(name)
    .split('_')
    .map((w) => w.charAt(0).toUpperCase() + w.slice(1))
    .join('');
}

export function workspaceName(canvasId) {
  return canvasId ? `ws_${canvasId.replace(/-/g, '_')}` : 'workspace';
}

// Inject a workspace namespace prefix into a topic name unless we are in QCar mode
// or the topic is already namespaced. Topics that start with `/` are treated as
// absolute and only get prefixed when they don't already live under `/{ws}/`.
export function enforceWorkspace(topic, { canvasId, isQCarMode } = {}) {
  let t = topic.startsWith('/') ? topic : '/' + topic;
  if (isQCarMode) return t;
  const ws = workspaceName(canvasId);
  if (!t.startsWith(`/${ws}/`)) {
    t = `/${ws}` + t;
  }
  return t;
}

// ── Live parameter tuning ──────────────────────────────────────────────────────
// Generated nodes copy their parameters into attributes once in __init__, so a
// plain `ros2 param set` (or the sim page's Params widget) would update the
// stored value without the running node ever noticing. Every generated node
// therefore registers `live_params(...)`: tunable parameters are converted and
// written straight onto the node, and everything else (topics, rates…) is
// rejected with an explicit "restart to apply" reason instead of silently
// doing nothing.

export const LIVE_PARAMS_IMPORT_PY = "from rcl_interfaces.msg import SetParametersResult";

export const LIVE_PARAMS_HELPER_PY = `def live_choice(*options):
    """Converter for string parameters that only accept a fixed set of values."""
    def conv(v):
        if str(v) not in options:
            raise ValueError(f"must be one of {', '.join(options)}")
        return str(v)
    return conv


def live_params(node, bindings):
    """Make \`ros2 param set\` (and the Params widget) retune a running node.

    bindings: {param_name: (target, converter)} — the new value goes through
    converter and is then written to the node attribute named by target (or
    passed to target when it is a callable). Unlisted parameters are only read
    at startup, so changing them is refused with a reason instead of silently
    having no effect.
    """
    def on_set(params):
        staged = []
        for p in params:
            if p.name in bindings:
                target, conv = bindings[p.name]
                try:
                    staged.append((p.name, target, conv(p.value)))
                except (TypeError, ValueError) as e:
                    return SetParametersResult(successful=False, reason=f'{p.name}: {e}')
            elif p.name != 'use_sim_time' and not p.name.startswith('qos_overrides.'):
                return SetParametersResult(
                    successful=False,
                    reason=f"'{p.name}' is only read at startup - restart the node to apply it")
        for name, target, value in staged:
            if callable(target):
                target(value)
            else:
                setattr(node, target, value)
            node.get_logger().info(f'[live param] {name} = {value}')
        return SetParametersResult(successful=True)
    return on_set`;

// Python lines (8-space indent, inside __init__) that register the live-tuning
// callback. `bindings` maps a parameter name to [target, converter], both raw
// Python source, e.g. { kp: ["'_kp'", "float"] }.
export function liveParamsInitPy(bindings = {}) {
  const entries = Object.entries(bindings);
  const body = entries.length
    ? `{\n${entries.map(([name, [target, conv]]) =>
        `            '${name}': (${target}, ${conv}),`).join("\n")}\n        }`
    : "{}";
  return `        # Live tuning: \`ros2 param set\` / the Params widget update these in place.
        self.add_on_set_parameters_callback(live_params(self, ${body}))`;
}

// Python literal for a float parameter default. JS prints 1.0 as "1", which
// ROS would declare as an INTEGER parameter — and then reject `param set kp 0.5`.
export function pyFloat(v, def = 0) {
  const n = Number.isFinite(parseFloat(v)) ? parseFloat(v) : def;
  return Number.isInteger(n) ? n.toFixed(1) : String(n);
}
