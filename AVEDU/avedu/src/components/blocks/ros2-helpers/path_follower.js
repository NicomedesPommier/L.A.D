// =============================================================================
// path_follower.js
// Shared closed-loop path follower used by the `sdcsRoadmap` and `purePursuit`
// generators (not a block of its own).
//
// A follower node gets its pieces from OTHER blocks wired into its input
// handles, the same way on every follower block:
//   steering      ← Stanley Controller or Pure Pursuit  (steering law + params)
//   speed         ← PID Controller                      (speed loop gains)
//   speedRef      ← Numeric Setpoint (value) or Constant Float (live topic)
//   lookahead     ← Numeric Setpoint / Constant Float value
//   goalTolerance ← Numeric Setpoint / Constant Float value
//   stop          ← any number of std_msgs/Bool publishers (OR'd)
//   correction    ← any number of Float32 steering errors in [-1, 1]
//                   (+ = target is to the RIGHT): Lane Detection, Lidar
//                   Centering, ... Wire one straight in (gain = the follower's
//                   correction gain) or through a PID Controller (its gains).
//                   Each is summed onto the steering angle; a stale one (no
//                   message within the timeout) contributes nothing.
//   speedLimit    ← any number of Float32 speed caps in m/s (negative = no
//                   limit): Traffic Light / Pedestrian Detector, ... The lowest
//                   fresh one caps v_ref.
// Parameter blocks (Stanley, PID, setpoints) become ROS parameters of the
// follower; topic blocks (Constant Float, detectors, ...) stay separate ROS
// nodes, so the whole pipeline can be started from one launch file.
// =============================================================================

import {
  enforceWorkspace,
  LIVE_PARAMS_IMPORT_PY, LIVE_PARAMS_HELPER_PY, liveParamsInitPy,
} from "./utils";

export const FOLLOWER_INPUT_HANDLES = [
  "steering", "speed", "speedRef", "lookahead", "goalTolerance",
  "correction", "speedLimit", "stop",
];

// Topic each block type publishes for a given signal kind. Defaults mirror the
// block's own defaults so an unedited block still resolves to the right topic.
const SIGNAL_TOPICS = {
  stop: {
    obstacleDetector:     (d) => d.detectedTopic || "/obstacle/detected",
    trafficLightDetector: (d) => d.stopTopic || "/traffic_light/stop",
    pedestrianDetector:   (d) => d.stopTopic || "/pedestrian/stop",
  },
  error: {
    laneDetection:  (d) => d.laneTopic || "/lane_center",
    lidarCentering: (d) => d.errorTopic || "/lidar_centering/error",
  },
  speedLimit: {
    trafficLightDetector: (d) => d.speedLimitTopic || "/traffic_light/speed_limit",
    pedestrianDetector:   (d) => d.speedLimitTopic || "/pedestrian/speed_limit",
  },
};

// Any other publisher (ROS2 Publisher, Constant Float, ...): its own topic.
export function signalTopic(node, kind) {
  const d = node?.data || {};
  const fromType = SIGNAL_TOPICS[kind]?.[node?.type];
  return fromType ? fromType(d) : d.topicName || d.outputTopic || "";
}

function pidGains(node) {
  const p = node?.data || {};
  return {
    kp: finite(p.kp) ?? 1.0,
    ki: finite(p.ki) ?? 0.0,
    kd: finite(p.kd) ?? 0.0,
    outMin: finite(p.outputMin) ?? -1.0,
    outMax: finite(p.outputMax) ?? 1.0,
    iMin: finite(p.integralMin) ?? -10.0,
    iMax: finite(p.integralMax) ?? 10.0,
  };
}

export function finite(v) {
  const n = typeof v === "number" ? v : parseFloat(v);
  return Number.isFinite(n) ? n : null;
}

// Scalar carried by a value block (Numeric Setpoint / Constant Float / ...).
function scalarOf(src) {
  const d = src?.data || {};
  return finite(d.numericValue) ?? finite(d.setpointValue) ?? finite(d.value);
}

// "a, b c" → ["a", "b", "c"]
export function parseTopicList(text) {
  return String(text || "")
    .split(/[,\s]+/)
    .map((t) => t.trim())
    .filter(Boolean);
}

// Steering law carried by a Stanley / Pure Pursuit block.
export function steeringOf(node) {
  const d = node?.data || {};
  if (node?.type === "stanleyController") {
    return {
      mode: "stanley",
      sourceId: node.id,
      k: finite(d.stanleyGain) ?? 1.0,
      softening: finite(d.softeningTerm) ?? 0.1,
      maxSteering: Math.abs(finite(d.maxSteering) ?? 0.45),
      wheelbase: finite(d.wheelbase) ?? 0.26,
    };
  }
  if (node?.type === "purePursuit") {
    return { mode: "pure_pursuit", sourceId: node.id, lookahead: finite(d.lookahead) };
  }
  return null;
}

/**
 * Resolve the blocks wired into a follower node's input handles.
 * Shared by the code generators (sync.js) and the block UIs so both agree.
 */
export function resolveFollowerInputs(nodeId, nodes = [], edges = []) {
  const sourcesOf = (handle) =>
    edges
      .filter((e) => e.target === nodeId && e.targetHandle === handle)
      .map((e) => nodes.find((n) => n.id === e.source))
      .filter(Boolean);

  const out = {
    steering: steeringOf(sourcesOf("steering")[0]),
    speedPid: null,
    speedRef: null,
    lookahead: null,
    goalTolerance: null,
    stopSources: [],
    corrections: [],
    speedLimits: [],
  };

  const pid = sourcesOf("speed")[0];
  if (pid?.type === "pidController") {
    out.speedPid = { sourceId: pid.id, ...pidGains(pid) };
  }

  const ref = sourcesOf("speedRef")[0];
  if (ref) {
    out.speedRef = {
      sourceId: ref.id,
      value: scalarOf(ref),
      // A Constant Float runs as its own node — follow its topic live.
      topic: ref.type === "constantFloat" ? ref.data?.outputTopic || "" : "",
    };
  }

  const la = sourcesOf("lookahead")[0];
  if (la) out.lookahead = { sourceId: la.id, value: scalarOf(la) };

  const gt = sourcesOf("goalTolerance")[0];
  if (gt) out.goalTolerance = { sourceId: gt.id, value: scalarOf(gt) };

  out.stopSources = sourcesOf("stop")
    .map((n) => ({ sourceId: n.id, type: n.type, topic: signalTopic(n, "stop") }))
    .filter((s) => s.topic);

  // error source → [PID Controller →] correction. A PID in between shapes the
  // error with its own gains; the measured error comes from the PID's input.
  out.corrections = sourcesOf("correction")
    .map((n) => {
      if (n.type !== "pidController") {
        return { sourceId: n.id, type: n.type, topic: signalTopic(n, "error"), pid: null };
      }
      const errEdge = edges.find((e) => e.target === n.id && e.targetHandle === "error");
      const errSrc = errEdge && nodes.find((m) => m.id === errEdge.source);
      if (!errSrc) return null;
      return {
        sourceId: errSrc.id,
        type: errSrc.type,
        topic: signalTopic(errSrc, "error"),
        pid: { sourceId: n.id, ...pidGains(n) },
      };
    })
    .filter((c) => c && c.topic);

  out.speedLimits = sourcesOf("speedLimit")
    .map((n) => ({ sourceId: n.id, type: n.type, topic: signalTopic(n, "speedLimit") }))
    .filter((s) => s.topic);

  return out;
}

/**
 * Effective follower settings: wired inputs win over the block's own fields.
 * `d` is the follower block's data; `defaults.steering` is the steering law
 * used when nothing is wired into `steering`.
 */
export function followerSettings(d, inputs = {}, defaults = {}) {
  const ctx = { canvasId: d.canvasId, isQCarMode: d?.isQCarMode || false };
  const steering = inputs.steering || defaults.steering || { mode: "pure_pursuit" };

  const stopList = [
    ...new Set(
      [...(inputs.stopSources || []).map((s) => s.topic), ...parseTopicList(d.stopTopics ?? "/stop")]
        .map((t) => enforceWorkspace(t, ctx))
    ),
  ];

  // Steering corrections: a direct wire uses the follower's correction gain
  // (P only); a PID in between brings its own gains and limits.
  const corrGain = finite(d.correctionGain) ?? 0.3;
  const corrections = (inputs.corrections || []).map((c) => {
    const p = c.pid;
    return {
      topic: enforceWorkspace(c.topic, ctx),
      type: c.type,
      viaPid: !!p,
      kp: p ? p.kp : corrGain,
      ki: p ? p.ki : 0.0,
      kd: p ? p.kd : 0.0,
      outMin: p ? p.outMin : -0.5,
      outMax: p ? p.outMax : 0.5,
      iMin: p ? p.iMin : -1.0,
      iMax: p ? p.iMax : 1.0,
    };
  });
  const speedLimitList = [
    ...new Set((inputs.speedLimits || []).map((s) => enforceWorkspace(s.topic, ctx))),
  ];

  return {
    ctx,
    corrections,
    speedLimitList,
    correctionTimeout: finite(d.correctionTimeout) ?? 0.3,
    steering,
    steeringWired: !!inputs.steering,
    pid: inputs.speedPid || null,
    lookahead:
      inputs.lookahead?.value ?? inputs.steering?.lookahead ?? finite(d.lookahead) ?? defaults.lookahead ?? 0.5,
    goalTolerance: inputs.goalTolerance?.value ?? finite(d.goalTolerance) ?? 0.25,
    speed: inputs.speedRef?.value ?? finite(d.speed) ?? 0.4,
    speedRefTopic: inputs.speedRef?.topic ? enforceWorkspace(inputs.speedRef.topic, ctx) : "",
    stopList,
    maxAngular: finite(d.maxAngular) ?? 1.5,
  };
}

const num = (v, def) => (finite(v) ?? def).toFixed(4);

// Header lines describing the wiring (comment block of the generated file).
export function followerHeaderLines(s) {
  const st = s.steering;
  const steeringLabel = st.mode === "stanley"
    ? `Stanley (k=${num(st.k, 1)}, eps=${num(st.softening, 0.1)}, max=${num(st.maxSteering, 0.45)} rad, L=${num(st.wheelbase, 0.26)} m)`
    : `Pure Pursuit (lookahead=${num(s.lookahead, 0.5)} m)`;
  const speedLabel = s.pid
    ? `PID (Kp=${num(s.pid.kp, 1)}, Ki=${num(s.pid.ki, 0)}, Kd=${num(s.pid.kd, 0)})`
    : "open loop (no PID wired)";
  return [
    `# Steering : ${steeringLabel}`,
    `# Speed    : ${speedLabel}`,
    `# Speed ref: ${s.speedRefTopic ? `${s.speedRefTopic} (Float32, live)` : `${num(s.speed, 0.4)} m/s`}`,
    `# Stop in  : ${s.stopList.length ? s.stopList.join(", ") : "(none)"}  (std_msgs/Bool, any True = stop)`,
    `# Correct  : ${s.corrections.length
      ? s.corrections.map((c) => `${c.topic} (${c.viaPid ? "PID" : "P"} kp=${num(c.kp, 0.3)})`).join(", ")
      : "(none)"}  (Float32 error, + = target right)`,
    `# Limit in : ${s.speedLimitList.length ? s.speedLimitList.join(", ") : "(none)"}  (Float32 m/s, lowest wins, < 0 = none)`,
  ].join("\n");
}

export const FOLLOWER_IMPORTS_PY = `import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import Bool, Float32
${LIVE_PARAMS_IMPORT_PY}`;

export const FOLLOWER_HELPERS_PY = `${LIVE_PARAMS_HELPER_PY}


def yaw_from_quat(q):
    # Planar yaw about +Z from a quaternion.
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def angle_wrap(th):
    return math.atan2(math.sin(th), math.cos(th))


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def csv_list(text):
    return [t.strip() for t in str(text).split(',') if t.strip()]


def csv_floats(text):
    return [float(t) for t in csv_list(text)]`;

/**
 * Python class for a follower node.
 *   pathMode "topic"   → subscribes nav_msgs/Path on path_topic.
 *   pathMode "roadmap" → `extraParamsPy` declares the route params and
 *                        `pathInitPy` must call self._set_waypoints(...);
 *                        the path is then broadcast (latched) on path_topic.
 */
export function followerClassPython({
  className, nodeName, nsOdom, nsPath, nsCmd, settings: s,
  pathMode = "topic", extraParamsPy = "", pathInitPy = "",
}) {
  const st = s.steering;
  const stan = st.mode === "stanley" ? st : {};
  const pid = s.pid || {};
  const isRoadmap = pathMode === "roadmap";
  // ROS 2 can't declare an empty list parameter, so per-correction values go
  // in comma-separated strings (one entry per correction topic).
  const corrCsv = (key, def) => s.corrections.map((c) => num(c[key], def)).join(",");

  return `class ${className}(Node):
    def __init__(self):
        super().__init__('${nodeName}')

        # ── topics ──────────────────────────────────────────────────────────
        self.declare_parameter('odom_topic',     '${nsOdom}')
        self.declare_parameter('path_topic',     '${nsPath}')
        self.declare_parameter('cmd_vel_topic',  '${nsCmd}')
        # Comma-separated std_msgs/Bool topics; the car stops while ANY is True.
        self.declare_parameter('stop_topics',    '${s.stopList.join(",")}')
        # Float32 speed caps [m/s]; the lowest fresh one wins, < 0 = no limit.
        self.declare_parameter('speed_limit_topics', '${s.speedLimitList.join(",")}')
        self.declare_parameter('speed_limit_timeout', 0.5)
        # Float32 steering errors in [-1, 1] (+ = target RIGHT), each through a
        # PID; values are comma-separated, one per topic.
        self.declare_parameter('correction_topics', '${s.corrections.map((c) => c.topic).join(",")}')
        self.declare_parameter('correction_kp',     '${corrCsv("kp", 0.3)}')
        self.declare_parameter('correction_ki',     '${corrCsv("ki", 0.0)}')
        self.declare_parameter('correction_kd',     '${corrCsv("kd", 0.0)}')
        self.declare_parameter('correction_min',    '${corrCsv("outMin", -0.5)}')   # rad
        self.declare_parameter('correction_max',    '${corrCsv("outMax", 0.5)}')    # rad
        self.declare_parameter('correction_i_min',  '${corrCsv("iMin", -1.0)}')
        self.declare_parameter('correction_i_max',  '${corrCsv("iMax", 1.0)}')
        self.declare_parameter('correction_timeout', ${num(s.correctionTimeout, 0.3)})   # s
${extraParamsPy}        # ── path tracking ───────────────────────────────────────────────────
        self.declare_parameter('lookahead',      ${num(s.lookahead, 0.5)})
        self.declare_parameter('goal_tolerance', ${num(s.goalTolerance, 0.25)})
        self.declare_parameter('max_angular',    ${num(s.maxAngular, 1.5)})
        # ── steering controller ('stanley' | 'pure_pursuit') ────────────────
        self.declare_parameter('steering_mode',  '${st.mode === "stanley" ? "stanley" : "pure_pursuit"}')
        self.declare_parameter('stanley_k',      ${num(stan.k, 1.0)})
        self.declare_parameter('stanley_softening', ${num(stan.softening, 0.1)})
        self.declare_parameter('max_steering',   ${num(stan.maxSteering, 0.45)})
        self.declare_parameter('wheelbase',      ${num(stan.wheelbase, 0.26)})
        # ── speed controller ('pid' | 'open_loop') ──────────────────────────
        self.declare_parameter('speed_mode',     '${s.pid ? "pid" : "open_loop"}')
        self.declare_parameter('speed',          ${num(s.speed, 0.4)})   # v_ref [m/s]
        self.declare_parameter('speed_ref_topic', '${s.speedRefTopic}')     # Float32, '' = fixed v_ref
        self.declare_parameter('kp',             ${num(pid.kp, 1.0)})
        self.declare_parameter('ki',             ${num(pid.ki, 0.0)})
        self.declare_parameter('kd',             ${num(pid.kd, 0.0)})
        self.declare_parameter('speed_min',      ${num(pid.outMin, -1.0)})
        self.declare_parameter('speed_max',      ${num(pid.outMax, 1.0)})
        self.declare_parameter('integral_min',   ${num(pid.iMin, -10.0)})
        self.declare_parameter('integral_max',   ${num(pid.iMax, 10.0)})

        gp = lambda name: self.get_parameter(name).value
        self._lookahead   = float(gp('lookahead'))
        self._goal_tol    = float(gp('goal_tolerance'))
        self._max_angular = float(gp('max_angular'))

        self._steering_mode = str(gp('steering_mode'))
        self._k_stanley   = float(gp('stanley_k'))
        self._softening   = float(gp('stanley_softening'))
        self._max_steer   = abs(float(gp('max_steering')))
        self._wheelbase   = max(float(gp('wheelbase')), 1e-3)

        self._speed_mode  = str(gp('speed_mode'))
        self._v_ref       = float(gp('speed'))
        self._kp, self._ki, self._kd = float(gp('kp')), float(gp('ki')), float(gp('kd'))
        self._v_min, self._v_max = float(gp('speed_min')), float(gp('speed_max'))
        self._i_min, self._i_max = float(gp('integral_min')), float(gp('integral_max'))

        # Pose + speed estimate (the browser sim publishes /odom with zero twist,
        # so speed is differentiated from the pose when twist is empty).
        self._x = self._y = self._theta = 0.0
        self._have_pose = False
        self._v_meas = 0.0
        self._last_pose_t = None

        # Speed PID memory
        self._ei = 0.0
        self._e_prev = None
        self._last_ctrl_t = None

        self._waypoints = []   # list of (x, y)
        self._idx = 0          # monotonic progress along the path
        self._search_pts = 10
${isRoadmap ? `${pathInitPy}
        # Latched QoS for the path: rosbridge (and the sim path visualizer)
        # subscribe with TRANSIENT_LOCAL durability, so a VOLATILE publisher gets
        # "incompatible QoS / no messages sent". Match it here.
        path_qos = QoSProfile(depth=1)
        path_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        path_qos.reliability = ReliabilityPolicy.RELIABLE
        self._path_pub = self.create_publisher(Path, gp('path_topic'), path_qos)
        self.create_timer(1.0, self._publish_path)   # 1 Hz path broadcast
` : `        self.create_subscription(Path, gp('path_topic'), self._path_cb, 10)
`}
        self._cmd_pub = self.create_publisher(Twist, gp('cmd_vel_topic'), 10)
        self.create_subscription(Odometry, gp('odom_topic'), self._odom_cb, 10)

        # Live speed reference from another node (e.g. a Constant Float block).
        ref_topic = str(gp('speed_ref_topic')).strip()
        if ref_topic:
            self.create_subscription(Float32, ref_topic, self._speed_ref_cb, 10)

        # Stop inputs: every node that can stop the car publishes a Bool.
        self._stop_flags = {}
        for topic in [t.strip() for t in str(gp('stop_topics')).split(',') if t.strip()]:
            self._stop_flags[topic] = False
            self.create_subscription(
                Bool, topic, lambda msg, t=topic: self._stop_cb(t, msg), 10)

        # Speed caps from other nodes (traffic light, pedestrian, ...).
        self._limit_timeout = float(gp('speed_limit_timeout'))
        self._limits = {}   # topic -> (value, stamp)
        for topic in csv_list(gp('speed_limit_topics')):
            self._limits[topic] = (None, None)
            self.create_subscription(
                Float32, topic, lambda msg, t=topic: self._limit_cb(t, msg), 10)

        # Steering corrections from other nodes (lane, lidar, ...).
        self._corr_timeout = float(gp('correction_timeout'))
        cols = [csv_floats(gp(k)) for k in ('correction_kp', 'correction_ki', 'correction_kd',
                                            'correction_min', 'correction_max',
                                            'correction_i_min', 'correction_i_max')]
        self._corr = []
        for i, topic in enumerate(csv_list(gp('correction_topics'))):
            kp, ki, kd, lo, hi, imin, imax = [col[i] if i < len(col) else d
                                              for col, d in zip(cols, (0.3, 0.0, 0.0, -0.5, 0.5, -1.0, 1.0))]
            self._corr.append(dict(topic=topic, kp=kp, ki=ki, kd=kd, lo=lo, hi=hi,
                                   imin=imin, imax=imax, e=0.0, t=None, ei=0.0, e_prev=None))
            self.create_subscription(
                Float32, topic, lambda msg, c=self._corr[-1]: self._corr_cb(c, msg), 10)

        self.create_timer(0.05, self._control)       # 20 Hz control loop

${liveParamsInitPy({
    lookahead:           ["'_lookahead'", "float"],
    goal_tolerance:      ["'_goal_tol'", "float"],
    max_angular:         ["'_max_angular'", "float"],
    steering_mode:       ["'_steering_mode'", "live_choice('stanley', 'pure_pursuit')"],
    stanley_k:           ["'_k_stanley'", "float"],
    stanley_softening:   ["'_softening'", "float"],
    max_steering:        ["'_max_steer'", "lambda v: abs(float(v))"],
    wheelbase:           ["'_wheelbase'", "lambda v: max(float(v), 1e-3)"],
    speed_mode:          ["'_speed_mode'", "live_choice('pid', 'open_loop')"],
    speed:               ["'_v_ref'", "float"],
    kp:                  ["'_kp'", "float"],
    ki:                  ["'_ki'", "float"],
    kd:                  ["'_kd'", "float"],
    speed_min:           ["'_v_min'", "float"],
    speed_max:           ["'_v_max'", "float"],
    integral_min:        ["'_i_min'", "float"],
    integral_max:        ["'_i_max'", "float"],
    speed_limit_timeout: ["'_limit_timeout'", "float"],
    correction_timeout:  ["'_corr_timeout'", "float"],
    correction_kp:       ["lambda vals: self._set_corr('kp', vals)", "csv_floats"],
    correction_ki:       ["lambda vals: self._set_corr('ki', vals)", "csv_floats"],
    correction_kd:       ["lambda vals: self._set_corr('kd', vals)", "csv_floats"],
    correction_min:      ["lambda vals: self._set_corr('lo', vals)", "csv_floats"],
    correction_max:      ["lambda vals: self._set_corr('hi', vals)", "csv_floats"],
    correction_i_min:    ["lambda vals: self._set_corr('imin', vals)", "csv_floats"],
    correction_i_max:    ["lambda vals: self._set_corr('imax', vals)", "csv_floats"],
  })}

        self.get_logger().info(
            f'steering={self._steering_mode} | speed={self._speed_mode} '
            f'v_ref={self._v_ref:.2f} | stop topics: {list(self._stop_flags) or "none"} '
            f'| corrections: {[c["topic"] for c in self._corr] or "none"} '
            f'| speed limits: {list(self._limits) or "none"}')

    def _set_corr(self, key, values):
        # Live tuning of one per-correction column (one value per topic).
        for c, v in zip(self._corr, values):
            c[key] = v

    # ── path ────────────────────────────────────────────────────────────────
    def _set_waypoints(self, pts):
        self._waypoints = list(pts)
        self._idx = 0   # new path → restart progress
        # Mean waypoint spacing → how many points the Stanley search looks ahead.
        n = len(self._waypoints)
        length = sum(math.hypot(self._waypoints[i + 1][0] - self._waypoints[i][0],
                                self._waypoints[i + 1][1] - self._waypoints[i][1])
                     for i in range(n - 1)) if n > 1 else 0.0
        spacing = length / (n - 1) if n > 1 else 0.01
        self._search_pts = max(10, int(2.0 * max(self._lookahead, 0.05) / max(spacing, 1e-4)))
${isRoadmap ? `
    def _publish_path(self):
        path = Path()
        path.header.frame_id = 'map'
        path.header.stamp = self.get_clock().now().to_msg()
        for (wx, wy) in self._waypoints:
            ps = PoseStamped()
            ps.header.frame_id = 'map'
            ps.pose.position.x = float(wx)
            ps.pose.position.y = float(wy)
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self._path_pub.publish(path)
` : `
    def _path_cb(self, msg):
        self._set_waypoints([(ps.pose.position.x, ps.pose.position.y) for ps in msg.poses])
`}
    # ── inputs ──────────────────────────────────────────────────────────────
    def _odom_cb(self, msg):
        p = msg.pose.pose.position
        now = self.get_clock().now().nanoseconds * 1e-9
        theta = yaw_from_quat(msg.pose.pose.orientation)
        twist_v = msg.twist.twist.linear.x
        if abs(twist_v) > 1e-6:
            self._v_meas = twist_v
        elif self._have_pose and self._last_pose_t is not None:
            dt = now - self._last_pose_t
            if dt > 1e-3:
                # signed forward speed from the pose delta, low-pass filtered
                v = ((p.x - self._x) * math.cos(theta) + (p.y - self._y) * math.sin(theta)) / dt
                self._v_meas = 0.7 * self._v_meas + 0.3 * v
        self._last_pose_t = now
        self._x, self._y, self._theta = p.x, p.y, theta
        self._have_pose = True

    def _speed_ref_cb(self, msg):
        self._v_ref = float(msg.data)

    def _stop_cb(self, topic, msg):
        self._stop_flags[topic] = bool(msg.data)

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _limit_cb(self, topic, msg):
        self._limits[topic] = (float(msg.data), self._now())

    def _corr_cb(self, c, msg):
        c['e'] = clamp(float(msg.data), -1.0, 1.0)
        c['t'] = self._now()

    # ── speed limits + steering corrections ─────────────────────────────────
    def _speed_target(self, now):
        # v_ref capped by the lowest fresh, non-negative speed limit.
        v = self._v_ref
        for value, stamp in self._limits.values():
            if (value is not None and value >= 0.0 and
                    now - stamp <= self._limit_timeout):
                v = min(v, value)
        return v

    def _correction_delta(self, now, dt):
        # Sum of every fresh correction, each through its own PID. A stale one
        # (sensor lost the lane, node died, ...) is skipped and its memory reset.
        total = 0.0
        for c in self._corr:
            if c['t'] is None or now - c['t'] > self._corr_timeout:
                c['ei'], c['e_prev'] = 0.0, None
                continue
            e = c['e']
            c['ei'] = clamp(c['ei'] + e * dt, c['imin'], c['imax'])
            de = 0.0 if c['e_prev'] is None else (e - c['e_prev']) / dt
            c['e_prev'] = e
            total += clamp(c['kp'] * e + c['ki'] * c['ei'] + c['kd'] * de, c['lo'], c['hi'])
        # + error = target to the RIGHT → steer right (negative angle).
        return clamp(-total, -self._max_steer, self._max_steer)

    # ── speed controller ────────────────────────────────────────────────────
    def _speed_command(self, v_target, dt):
        if self._speed_mode != 'pid':
            return v_target
        # cmd_vel is already a velocity, so v_target is fed forward and the PID
        # corrects the measured speed error around it.
        e = v_target - self._v_meas
        self._ei = clamp(self._ei + e * dt, self._i_min, self._i_max)
        de = 0.0 if self._e_prev is None else (e - self._e_prev) / dt
        self._e_prev = e
        u = v_target + self._kp * e + self._ki * self._ei + self._kd * de
        return clamp(u, self._v_min, self._v_max)

    def _reset_speed_pid(self):
        self._ei = 0.0
        self._e_prev = None

    # ── steering controllers ────────────────────────────────────────────────
    def _advance_lookahead(self):
        # Advance progress monotonically past points we're already within a
        # lookahead of. Starting from the current index (not 0) means a LOOPING
        # route (start == end) does not think it is already at the goal on spawn.
        n = len(self._waypoints)
        while (self._idx < n - 1 and
               math.hypot(self._waypoints[self._idx][0] - self._x,
                          self._waypoints[self._idx][1] - self._y) < self._lookahead):
            self._idx += 1

    def _advance_nearest(self, px, py):
        # Closest path point to (px, py), searched forward from the current
        # progress only, so a looping route never jumps back to its start.
        n = len(self._waypoints)
        best_i, best_d = self._idx, float('inf')
        for i in range(self._idx, min(n, self._idx + self._search_pts)):
            d = math.hypot(self._waypoints[i][0] - px, self._waypoints[i][1] - py)
            if d < best_d:
                best_i, best_d = i, d
        self._idx = best_i

    def _pure_pursuit(self, v, delta_corr=0.0):
        # Pure-pursuit curvature → yaw rate (angular.z = v · curvature),
        # plus the corrections' steering angle through the bicycle model.
        target = self._waypoints[self._idx]
        dx = target[0] - self._x
        dy = target[1] - self._y
        cos_t, sin_t = math.cos(self._theta), math.sin(self._theta)
        local_x =  cos_t * dx + sin_t * dy
        local_y = -sin_t * dx + cos_t * dy
        ld = math.hypot(dx, dy)
        if ld < 1e-3:
            return 0.0, 0.0
        angular_z = v * (2.0 * local_y / (ld * ld)) + v * math.tan(delta_corr) / self._wheelbase
        linear_x = v if local_x > 0.0 else v * 0.4   # slow down if target is behind
        return linear_x, angular_z

    def _stanley(self, v, delta_corr=0.0):
        # delta = heading_error + atan2(k * cross_track_error, |v| + softening)
        # v here is the MEASURED speed (from /odom), not the reference.
        n = len(self._waypoints)
        i = min(self._idx, n - 2)
        x1, y1 = self._waypoints[i]
        x2, y2 = self._waypoints[i + 1]
        th_path = math.atan2(y2 - y1, x2 - x1)

        fx = self._x + self._wheelbase * math.cos(self._theta)   # front axle
        fy = self._y + self._wheelbase * math.sin(self._theta)
        tx, ty = math.cos(th_path), math.sin(th_path)
        # > 0 when the path is to the LEFT of the front axle → steer left
        e_ct = tx * (y1 - fy) - ty * (x1 - fx)
        psi_e = angle_wrap(th_path - self._theta)

        delta = psi_e + math.atan2(self._k_stanley * e_ct, abs(self._v_meas) + self._softening)
        delta = clamp(delta + delta_corr, -self._max_steer, self._max_steer)
        # Bicycle model: steering angle → yaw rate for the Twist command.
        angular_z = v * math.tan(delta) / self._wheelbase
        return v, angular_z

    # ── main loop ───────────────────────────────────────────────────────────
    def _control(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        dt = 0.05 if self._last_ctrl_t is None else max(now - self._last_ctrl_t, 1e-3)
        self._last_ctrl_t = now

        if any(self._stop_flags.values()):
            self._reset_speed_pid()             # no integral wind-up while held
            self._cmd_pub.publish(Twist())      # a stop input is active
            return

        n = len(self._waypoints)
        if not self._have_pose or n < 2:
            self._cmd_pub.publish(Twist())      # nothing to follow — hold still
            return

        if self._steering_mode == 'stanley':
            self._advance_nearest(self._x + self._wheelbase * math.cos(self._theta),
                                  self._y + self._wheelbase * math.sin(self._theta))
        else:
            self._advance_lookahead()

        # Goal only once we have actually consumed the whole path.
        gx, gy = self._waypoints[-1]
        if self._idx >= n - 2 and math.hypot(gx - self._x, gy - self._y) < self._goal_tol:
            self._reset_speed_pid()
            self._cmd_pub.publish(Twist())   # reached the goal
            return

        v_target = self._speed_target(now)
        if v_target <= 1e-3:
            self._reset_speed_pid()
            self._cmd_pub.publish(Twist())   # a speed limit of 0 holds the car
            return

        v = self._speed_command(v_target, dt)
        delta_corr = self._correction_delta(now, dt)
        if self._steering_mode == 'stanley':
            linear_x, angular_z = self._stanley(v, delta_corr)
        else:
            linear_x, angular_z = self._pure_pursuit(v, delta_corr)

        twist = Twist()
        twist.linear.x = float(linear_x)
        twist.angular.z = float(clamp(angular_z, -self._max_angular, self._max_angular))
        self._cmd_pub.publish(twist)
`;
}
