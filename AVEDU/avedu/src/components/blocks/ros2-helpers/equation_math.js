// =============================================================================
// equation_math.js
// The small math language of the Equation Law block (equation_law.js).
//
// A program is one assignment per line, run top to bottom every tick:
//
//   # feed-forward + feedback
//   ff    = kff * atan(L * curvature)
//   fb    = kh * heading_error - (kp * cte + kd * deriv(cte))
//   steer = direction * (ff + fb)
//
// Every name is one of:
//   input      — a variable the block's input sources provide (cte, front, …)
//   local      — assigned on an earlier line (ff, fb, …); may be reassigned
//   constant   — pi, inf, dt (tick period, s), t (time since start, s)
//   parameter  — anything else: becomes a live ROS parameter with a slider
//
// The text is never handed to Python's eval: it is parsed here into an AST,
// checked against a fixed list of functions, and re-emitted as Python source
// (toPython) — or evaluated in the browser for the preview plot (evaluate).
// =============================================================================

// ── Function catalogue ──────────────────────────────────────────────────────
// args: [min, max] argument count (max = Infinity for variadic).
// py:   Python source from already-emitted argument strings.
// js:   browser evaluation (preview). Stateful helpers use their STATIC
//       approximation there (integral → 0, deriv → 0, filters → their input):
//       the preview shows the law's shape, not its dynamics.
// stateful: needs per-call-site memory in the generated node.
export const FUNCTIONS = {
  abs:   { args: [1, 1], py: (a) => `abs(${a[0]})`,              js: Math.abs,  doc: "absolute value" },
  sign:  { args: [1, 1], py: (a) => `_sign(${a[0]})`,            js: (x) => (x > 0 ? 1 : x < 0 ? -1 : 0), doc: "−1, 0 or +1" },
  sqrt:  { args: [1, 1], py: (a) => `math.sqrt(${a[0]})`,        js: Math.sqrt, doc: "square root" },
  exp:   { args: [1, 1], py: (a) => `math.exp(${a[0]})`,         js: Math.exp,  doc: "eˣ" },
  log:   { args: [1, 1], py: (a) => `math.log(${a[0]})`,         js: Math.log,  doc: "natural log" },
  sin:   { args: [1, 1], py: (a) => `math.sin(${a[0]})`,         js: Math.sin,  doc: "sine (rad)" },
  cos:   { args: [1, 1], py: (a) => `math.cos(${a[0]})`,         js: Math.cos,  doc: "cosine (rad)" },
  tan:   { args: [1, 1], py: (a) => `math.tan(${a[0]})`,         js: Math.tan,  doc: "tangent (rad)" },
  asin:  { args: [1, 1], py: (a) => `math.asin(${a[0]})`,        js: Math.asin, doc: "arc sine" },
  acos:  { args: [1, 1], py: (a) => `math.acos(${a[0]})`,        js: Math.acos, doc: "arc cosine" },
  atan:  { args: [1, 1], py: (a) => `math.atan(${a[0]})`,        js: Math.atan, doc: "arc tangent" },
  tanh:  { args: [1, 1], py: (a) => `math.tanh(${a[0]})`,        js: Math.tanh, doc: "smooth saturation" },
  atan2: { args: [2, 2], py: (a) => `math.atan2(${a[0]}, ${a[1]})`, js: Math.atan2, doc: "atan2(y, x)" },
  hypot: { args: [2, 2], py: (a) => `math.hypot(${a[0]}, ${a[1]})`, js: Math.hypot, doc: "√(x² + y²)" },
  min:   { args: [2, Infinity], py: (a) => `min(${a.join(", ")})`, js: Math.min, doc: "smallest" },
  max:   { args: [2, Infinity], py: (a) => `max(${a.join(", ")})`, js: Math.max, doc: "largest" },
  clamp: { args: [3, 3], py: (a) => `_clamp(${a.join(", ")})`,
           js: (x, lo, hi) => Math.min(Math.max(x, lo), hi), doc: "clamp(x, lo, hi)" },
  deadzone: { args: [2, 2], py: (a) => `_deadzone(${a[0]}, ${a[1]})`,
           js: (x, w) => (Math.abs(x) <= Math.abs(w) ? 0 : x - Math.sign(x) * Math.abs(w)), doc: "deadzone(x, w): 0 inside ±w" },
  wrap:  { args: [1, 1], py: (a) => `_wrap(${a[0]})`,
           js: (x) => Math.atan2(Math.sin(x), Math.cos(x)), doc: "angle wrapped to (−π, π]" },
  // `if` is lazy (only the chosen branch runs) — see emit/eval.
  if:    { args: [3, 3], lazy: true, doc: "if(cond, then, else)" },

  // ── stateful (memory between ticks) ──
  integral:   { args: [1, 2], stateful: true, js: () => 0,
                doc: "∫x dt  — integral(x, limit) clamps it to ±limit (anti-windup)" },
  deriv:      { args: [1, 1], stateful: true, js: () => 0, doc: "dx/dt" },
  lowpass:    { args: [2, 2], stateful: true, js: (x) => x, doc: "lowpass(x, tau): 1st-order filter, tau in s" },
  prev:       { args: [1, 1], stateful: true, js: (x) => x, doc: "x on the previous tick" },
  rate_limit: { args: [2, 2], stateful: true, js: (x) => x, doc: "rate_limit(x, r): changes at most r per second (starts at 0)" },
};

export const CONSTANTS = {
  pi:  { py: "math.pi",   js: Math.PI,  doc: "π" },
  inf: { py: "math.inf",  js: Infinity, doc: "infinity" },
  dt:  { py: "dt",        js: 0.05,     doc: "tick period (s)" },
  t:   { py: "t",         js: 0,        doc: "time since start (s)" },
};

const KEYWORDS = new Set(["and", "or", "not"]);

// Names the generated node already uses as ROS parameters.
export const RESERVED_PARAMS = new Set(["rate_hz", "timeout", "use_sim_time"]);

// ── Tokenizer ───────────────────────────────────────────────────────────────
const TOKEN_RE = /\s*(?:(\d+\.?\d*(?:[eE][+-]?\d+)?|\.\d+(?:[eE][+-]?\d+)?)|([A-Za-z_][A-Za-z0-9_]*)|(\*\*|<=|>=|==|!=|[-+*/^%(),<>=]))/y;

function tokenize(src) {
  const tokens = [];
  TOKEN_RE.lastIndex = 0;
  let pos = 0;
  while (pos < src.length) {
    if (/^\s*$/.test(src.slice(pos))) break;
    TOKEN_RE.lastIndex = pos;
    const m = TOKEN_RE.exec(src);
    if (!m) {
      const bad = src.slice(pos).trimStart()[0];
      throw new Error(`unexpected character '${bad}'`);
    }
    pos = TOKEN_RE.lastIndex;
    if (m[1] !== undefined) tokens.push({ k: "num", v: parseFloat(m[1]) });
    else if (m[2] !== undefined) tokens.push({ k: KEYWORDS.has(m[2]) ? "op" : "id", v: m[2] });
    else tokens.push({ k: "op", v: m[3] === "**" ? "^" : m[3] });
  }
  return tokens;
}

// ── Parser (precedence climbing) ────────────────────────────────────────────
// Low → high: or · and · not · comparison · + − · * / % · unary − · ^ (right)
const BINARY = {
  or: 1, and: 2,
  "<": 4, "<=": 4, ">": 4, ">=": 4, "==": 4, "!=": 4,
  "+": 5, "-": 5,
  "*": 6, "/": 6, "%": 6,
  "^": 8,
};
const COMPARISON = new Set(["<", "<=", ">", ">=", "==", "!="]);

export function parseExpression(src) {
  const tokens = tokenize(src);
  let i = 0;
  const peek = () => tokens[i];
  const next = () => tokens[i++];
  const expectOp = (v) => {
    const tk = next();
    if (!tk || tk.k !== "op" || tk.v !== v) {
      throw new Error(tk ? `expected '${v}' but found '${tk.v}'` : `expected '${v}' at the end`);
    }
  };

  function primary() {
    const tk = next();
    if (!tk) throw new Error("the expression ends too early");
    if (tk.k === "num") return { t: "num", v: tk.v };
    if (tk.k === "id") {
      if (peek() && peek().k === "op" && peek().v === "(") {
        next();
        const args = [];
        if (!(peek() && peek().k === "op" && peek().v === ")")) {
          for (;;) {
            args.push(expr(0));
            if (peek() && peek().k === "op" && peek().v === ",") { next(); continue; }
            break;
          }
        }
        expectOp(")");
        return { t: "call", name: tk.v, args };
      }
      return { t: "var", name: tk.v };
    }
    if (tk.v === "(") {
      const e = expr(0);
      expectOp(")");
      return e;
    }
    if (tk.v === "-" || tk.v === "+") {
      // Unary minus binds looser than ^ :  -x^2 = -(x^2)
      const a = expr(7);
      return tk.v === "-" ? { t: "un", op: "-", a } : a;
    }
    if (tk.v === "not") return { t: "un", op: "not", a: expr(3) };
    if (tk.v === "=") throw new Error("'=' only goes once, after the name on the left (use == to compare)");
    throw new Error(`unexpected '${tk.v}'`);
  }

  function expr(minPrec) {
    let left = primary();
    for (;;) {
      const tk = peek();
      if (!tk || tk.k !== "op" || !(tk.v in BINARY)) break;
      const prec = BINARY[tk.v];
      if (prec < minPrec) break;
      next();
      if (COMPARISON.has(tk.v) && left.t === "bin" && COMPARISON.has(left.op)) {
        throw new Error("chained comparisons (a < b < c) aren't supported — use 'and'");
      }
      // ^ is right-associative; the rest are left-associative.
      const right = expr(tk.v === "^" ? prec : prec + 1);
      left = { t: "bin", op: tk.v, a: left, b: right };
    }
    return left;
  }

  if (tokens.length === 0) throw new Error("empty expression");
  const ast = expr(0);
  if (i < tokens.length) throw new Error(`unexpected '${tokens[i].v}'`);
  return ast;
}

// One statement per line: `name = expression`. `#` starts a comment.
export function parseProgram(text) {
  const statements = [];
  const errors = [];
  String(text || "").split(/\r?\n/).forEach((raw, idx) => {
    const line = idx + 1;
    const src = raw.replace(/#.*$/, "").trim();
    if (!src) return;
    const m = /^([A-Za-z_][A-Za-z0-9_]*)\s*=(?!=)\s*(.*)$/.exec(src);
    if (!m) {
      errors.push({ line, msg: "each line must look like  name = expression" });
      return;
    }
    try {
      statements.push({ line, name: m[1], expr: parseExpression(m[2]) });
    } catch (e) {
      errors.push({ line, msg: e.message });
    }
  });
  return { statements, errors };
}

// ── Analysis ────────────────────────────────────────────────────────────────
function walk(ast, fn) {
  fn(ast);
  if (ast.t === "un") walk(ast.a, fn);
  else if (ast.t === "bin") { walk(ast.a, fn); walk(ast.b, fn); }
  else if (ast.t === "call") ast.args.forEach((a) => walk(a, fn));
}

function editDistance(a, b) {
  const dp = Array.from({ length: a.length + 1 }, (_, i) => [i]);
  for (let j = 1; j <= b.length; j++) dp[0][j] = j;
  for (let i = 1; i <= a.length; i++) {
    for (let j = 1; j <= b.length; j++) {
      dp[i][j] = Math.min(dp[i - 1][j] + 1, dp[i][j - 1] + 1,
        dp[i - 1][j - 1] + (a[i - 1] === b[j - 1] ? 0 : 1));
    }
  }
  return dp[a.length][b.length];
}

/**
 * Classify every name and check the program.
 * @param {string} text           the equations
 * @param {string[]} inputNames   variables the input sources provide
 * @returns {{ statements, errors, warnings, params, inputsUsed, locals, stateSites }}
 *   params      — parameter names in order of first use
 *   inputsUsed  — input names the program reads
 *   locals      — assigned names in order of first assignment
 *   stateSites  — number of stateful call sites (each call gets `site` set)
 */
export function analyzeProgram(text, inputNames = []) {
  const { statements, errors } = parseProgram(text);
  const warnings = [];
  const inputs = new Set(inputNames);
  const assignedAt = new Map();            // name → first line it is assigned on
  statements.forEach((s) => { if (!assignedAt.has(s.name)) assignedAt.set(s.name, s.line); });

  const params = [];
  const inputsUsed = new Set();
  const locals = [];
  const defined = new Set();
  const sites = { n: 0 };      // stateful call sites, numbered in order

  for (const s of statements) {
    if (inputs.has(s.name)) {
      errors.push({ line: s.line, msg: `'${s.name}' is an input — give the result a different name` });
    } else if (s.name in CONSTANTS || s.name in FUNCTIONS) {
      errors.push({ line: s.line, msg: `'${s.name}' is a built-in name — pick another` });
    }
    walk(s.expr, (n) => {
      if (n.t === "call") {
        const fn = FUNCTIONS[n.name];
        if (!fn) {
          errors.push({ line: s.line, msg: `unknown function '${n.name}(…)'` });
          return;
        }
        const [lo, hi] = fn.args;
        if (n.args.length < lo || n.args.length > hi) {
          const want = lo === hi ? `${lo}` : hi === Infinity ? `${lo} or more` : `${lo}–${hi}`;
          errors.push({ line: s.line, msg: `${n.name}() takes ${want} argument${lo === 1 && hi === 1 ? "" : "s"}, got ${n.args.length}` });
        }
        if (fn.stateful) n.site = sites.n++;
      } else if (n.t === "var") {
        const name = n.name;
        if (name in FUNCTIONS) {
          errors.push({ line: s.line, msg: `'${name}' is a function — call it like ${name}(x)` });
        } else if (defined.has(name)) {
          // local, assigned on an earlier line
        } else if (inputs.has(name)) {
          inputsUsed.add(name);
        } else if (name in CONSTANTS) {
          // constant
        } else if (assignedAt.has(name)) {
          errors.push({ line: s.line, msg: `'${name}' is used before line ${assignedAt.get(name)} sets it` });
        } else if (!params.includes(name)) {
          if (RESERVED_PARAMS.has(name)) {
            errors.push({ line: s.line, msg: `'${name}' is reserved by the node — rename it` });
          } else {
            params.push(name);
          }
        }
      }
    });
    if (!defined.has(s.name)) { defined.add(s.name); locals.push(s.name); }
  }

  // A parameter that looks like a misspelt input is almost always a typo.
  for (const p of params) {
    if (p.length < 4) continue;
    const near = inputNames.find((n) => n.length >= 4 && editDistance(p, n) <= 2);
    if (near) warnings.push({ msg: `'${p}' became a parameter — did you mean the input '${near}'?` });
  }

  errors.sort((a, b) => a.line - b.line);
  return { statements, errors, warnings, params, inputsUsed: [...inputsUsed], locals, stateSites: sites.n };
}

// ── Python emitter ──────────────────────────────────────────────────────────
// Every user name becomes `v_<name>` in Python: no clash with keywords,
// builtins or the node's own variables.
export const pyName = (name) => `v_${name}`;

function pyNumber(v) {
  if (!Number.isFinite(v)) return v > 0 ? "math.inf" : "-math.inf";
  const s = String(v);
  return /[.eE]/.test(s) ? s : `${s}.0`;
}

export function toPython(ast) {
  switch (ast.t) {
    case "num": return pyNumber(ast.v);
    // Inputs and locals can't be named like a constant (checked), so a
    // constant's name always means the constant.
    case "var": return ast.name in CONSTANTS ? CONSTANTS[ast.name].py : pyName(ast.name);
    case "un":  return ast.op === "not" ? `(not ${toPython(ast.a)})` : `(-${toPython(ast.a)})`;
    case "bin": {
      const a = toPython(ast.a), b = toPython(ast.b);
      if (ast.op === "^") return `_pow(${a}, ${b})`;
      if (ast.op === "and" || ast.op === "or") return `(bool(${a}) ${ast.op} bool(${b}))`;
      return `(${a} ${ast.op} ${b})`;
    }
    case "call": {
      const args = ast.args.map(toPython);
      const fn = FUNCTIONS[ast.name];
      if (ast.name === "if") return `(${args[1]} if ${args[0]} else ${args[2]})`;
      if (fn.stateful) return `self._${ast.name}(${ast.site}, ${args.join(", ")})`;
      return fn.py(args);
    }
    default: throw new Error(`bad node ${ast.t}`);
  }
}

// ── Browser evaluator (preview) ─────────────────────────────────────────────
function evalNode(ast, env) {
  switch (ast.t) {
    case "num": return ast.v;
    case "var":
      if (ast.name in env) return env[ast.name];
      if (ast.name in CONSTANTS) return CONSTANTS[ast.name].js;
      return NaN;
    case "un": {
      const a = evalNode(ast.a, env);
      return ast.op === "not" ? (a ? 0 : 1) : -a;
    }
    case "bin": {
      const a = evalNode(ast.a, env);
      if (ast.op === "and") return a && evalNode(ast.b, env) ? 1 : 0;
      if (ast.op === "or") return a || evalNode(ast.b, env) ? 1 : 0;
      const b = evalNode(ast.b, env);
      switch (ast.op) {
        case "+": return a + b;
        case "-": return a - b;
        case "*": return a * b;
        case "/": return a / b;
        case "%": return a - b * Math.floor(a / b);   // Python's sign convention
        case "^": return Math.pow(a, b);
        case "<": return a < b ? 1 : 0;
        case "<=": return a <= b ? 1 : 0;
        case ">": return a > b ? 1 : 0;
        case ">=": return a >= b ? 1 : 0;
        case "==": return a === b ? 1 : 0;
        case "!=": return a !== b ? 1 : 0;
        default: return NaN;
      }
    }
    case "call": {
      if (ast.name === "if") return evalNode(ast.args[0], env) ? evalNode(ast.args[1], env) : evalNode(ast.args[2], env);
      const fn = FUNCTIONS[ast.name];
      if (!fn) return NaN;
      return fn.js(...ast.args.map((a) => evalNode(a, env)));
    }
    default: return NaN;
  }
}

/** Run the statements once on `env` (inputs + params); returns all variables. */
export function evaluate(statements, env) {
  const vars = { ...env };
  for (const s of statements) vars[s.name] = evalNode(s.expr, vars);
  return vars;
}

// ── Pretty printer (readable math under the editor) ─────────────────────────
const GREEK = {
  alpha: "α", beta: "β", gamma: "γ", delta: "δ", epsilon: "ε", theta: "θ",
  kappa: "κ", lambda: "λ", mu: "μ", omega: "ω", phi: "φ", psi: "ψ",
  rho: "ρ", sigma: "σ", tau: "τ", pi: "π", inf: "∞",
};
const SUPERSCRIPT = { 2: "²", 3: "³" };
const PRETTY_OP = { "*": "·", "<=": "≤", ">=": "≥", "!=": "≠", and: "∧", or: "∨" };

function prettyName(name) {
  const [base, ...rest] = name.split("_");
  const b = GREEK[base] || base;
  return rest.length ? `${b}_${rest.map((r) => GREEK[r] || r).join("_")}` : b;
}

export function prettyExpr(ast, parentPrec = 0) {
  switch (ast.t) {
    case "num": return Number.isFinite(ast.v) ? String(ast.v) : "∞";
    case "var": return prettyName(ast.name);
    case "un": {
      const s = ast.op === "not" ? `¬${prettyExpr(ast.a, 7)}` : `−${prettyExpr(ast.a, 7)}`;
      return parentPrec > 7 ? `(${s})` : s;
    }
    case "bin": {
      const prec = BINARY[ast.op];
      let s;
      if (ast.op === "^" && ast.b.t === "num" && SUPERSCRIPT[ast.b.v]) {
        s = `${prettyExpr(ast.a, 9)}${SUPERSCRIPT[ast.b.v]}`;
      } else {
        const op = PRETTY_OP[ast.op] || (ast.op === "-" ? "−" : ast.op);
        const right = prettyExpr(ast.b, ast.op === "^" ? prec : prec + 1);
        s = `${prettyExpr(ast.a, ast.op === "^" ? prec + 1 : prec)} ${op} ${right}`;
      }
      return prec < parentPrec ? `(${s})` : s;
    }
    case "call": {
      const a = ast.args.map((x) => prettyExpr(x, 0));
      switch (ast.name) {
        case "abs": return `|${a[0]}|`;
        case "sqrt": return `√(${a[0]})`;
        case "integral": return a.length > 1 ? `∫(${a[0]})dt|≤${a[1]}` : `∫(${a[0]})dt`;
        case "deriv": return `d(${a[0]})/dt`;
        case "if": return `[${a[1]} if ${a[0]} else ${a[2]}]`;
        default: return `${ast.name}(${a.join(", ")})`;
      }
    }
    default: return "?";
  }
}

export function prettyStatement(s) {
  return `${prettyName(s.name)} = ${prettyExpr(s.expr)}`;
}
