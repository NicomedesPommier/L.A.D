import fs from "fs";
import path from "path";
import {
  parseExpression, analyzeProgram, evaluate, toPython, prettyStatement, parseProgram,
} from "./equation_math";
import {
  EQUATION_PRESETS, presetData, checkEquationLaw, generateEquationLawCode, sourceVariables, newSource,
} from "./equation_law";

const run = (text, env = {}) => {
  const a = analyzeProgram(text, Object.keys(env));
  expect(a.errors).toEqual([]);
  return evaluate(a.statements, env);
};

describe("equation_math parser", () => {
  test("precedence and associativity", () => {
    expect(run("y = 1 + 2 * 3").y).toBe(7);
    expect(run("y = 2 ^ 3 ^ 2").y).toBe(512);          // right-assoc
    expect(run("y = -2 ^ 2").y).toBe(-4);              // -(2^2)
    expect(run("y = 2 ** 3").y).toBe(8);
    expect(run("y = 10 - 4 - 3").y).toBe(3);           // left-assoc
    expect(run("y = 12 / 3 / 2").y).toBe(2);
    expect(run("y = (1 + 2) * 3").y).toBe(9);
    expect(run("y = 2 * -3").y).toBe(-6);
    expect(run("y = -7 % 3").y).toBe(2);               // Python sign convention
  });

  test("logic, comparisons and lazy if", () => {
    expect(run("y = if(x > 0, 1, -1)", { x: 2 }).y).toBe(1);
    expect(run("y = if(x > 0, 1, -1)", { x: -2 }).y).toBe(-1);
    expect(run("y = x > 0 and x < 1", { x: 0.5 }).y).toBe(1);
    expect(run("y = not x", { x: 0 }).y).toBe(1);
    expect(run("y = if(x == 0, 0, 1 / x)", { x: 0 }).y).toBe(0);
  });

  test("functions", () => {
    expect(run("y = clamp(5, 0, 1)").y).toBe(1);
    expect(run("y = min(3, 1, 2)").y).toBe(1);
    expect(run("y = deadzone(0.05, 0.1)").y).toBe(0);
    expect(run("y = deadzone(-0.3, 0.1)").y).toBeCloseTo(-0.2);
    expect(run("y = wrap(3 * pi / 2)").y).toBeCloseTo(-Math.PI / 2);
    expect(run("y = atan2(1, 1)").y).toBeCloseTo(Math.PI / 4);
    // stateful helpers: static approximation in the preview
    expect(run("y = integral(x) + deriv(x)", { x: 3 }).y).toBe(0);
    expect(run("y = lowpass(x, 0.2)", { x: 3 }).y).toBe(3);
  });

  test("sequential locals and reassignment", () => {
    const v = run("e = r - y\nu = k * e\nu = u + 1", { r: 1, y: 0.25, k: 2 });
    expect(v.u).toBe(2.5);
  });

  test("syntax errors carry the line number", () => {
    const { errors } = parseProgram("a = 1\nb = (2 +\nc 3\nd == 4");
    expect(errors.map((e) => e.line)).toEqual([2, 3, 4]);
    expect(() => parseExpression("a < b < c")).toThrow(/chained/);
    expect(() => parseExpression("1 $ 2")).toThrow(/unexpected character/);
  });
});

describe("analyzeProgram", () => {
  test("classifies inputs, params, locals and stateful sites", () => {
    const a = analyzeProgram("ff = kff * atan(L * curvature)\nu = ff + kp * cte + ki * integral(cte) + kd * deriv(cte)", ["cte", "curvature", "v"]);
    expect(a.errors).toEqual([]);
    expect(a.params).toEqual(["kff", "L", "kp", "ki", "kd"]);
    expect(a.inputsUsed.sort()).toEqual(["cte", "curvature"]);
    expect(a.locals).toEqual(["ff", "u"]);
    expect(a.stateSites).toBe(2);
  });

  test("reports misuse", () => {
    const a = analyzeProgram("cte = 1\ny = foo(2)\nz = sqrt(1, 2)\nw = later + 1\nlater = 2\npi = 3\nq = abs", ["cte"]);
    const msgs = a.errors.map((e) => `${e.line}:${e.msg}`).join("\n");
    expect(msgs).toMatch(/1:'cte' is an input/);
    expect(msgs).toMatch(/2:unknown function 'foo/);
    expect(msgs).toMatch(/3:sqrt\(\) takes 1 argument/);
    expect(msgs).toMatch(/4:'later' is used before line 5/);
    expect(msgs).toMatch(/6:'pi' is a built-in/);
    expect(msgs).toMatch(/7:'abs' is a function/);
  });

  test("warns when a parameter looks like a misspelt input", () => {
    const a = analyzeProgram("y = k * cte_frnt", ["cte_front"]);
    expect(a.warnings[0].msg).toMatch(/did you mean the input 'cte_front'/);
  });

  test("python emission never uses raw names", () => {
    const [s] = analyzeProgram("y = x ^ 0.5 + if(a and b, integral(x, 2), pi)", ["x", "a", "b"]).statements;
    const py = toPython(s.expr);
    expect(py).toContain("_pow(v_x, 0.5)");
    expect(py).toContain("(bool(v_a) and bool(v_b))");
    expect(py).toContain("self._integral(0, v_x, 2.0)");
    expect(py).toContain("math.pi");
  });

  test("pretty printing", () => {
    const [s] = analyzeProgram("delta = k_ff * atan(L * kappa) + abs(x) ^ 2 + sqrt(y)", ["x", "y", "kappa"]).statements;
    expect(prettyStatement(s)).toBe("δ = k_ff · atan(L · κ) + |x|² + √(y)");
  });
});

describe("equation_law generator", () => {
  test.each(Object.keys(EQUATION_PRESETS))("preset %s checks clean and generates a node", (key) => {
    const d = { ...presetData(key), canvasId: "abc-123" };
    const { errors } = checkEquationLaw(d);
    expect(errors).toEqual([]);
    const code = generateEquationLawCode(d);
    expect(code).toContain(`class `);
    expect(code).not.toContain("raise SystemExit");
    expect(code).toContain("/ws_abc_123/");            // workspace namespace in the sim
    if (process.env.EQ_LAW_DUMP) {
      fs.mkdirSync(process.env.EQ_LAW_DUMP, { recursive: true });
      fs.writeFileSync(path.join(process.env.EQ_LAW_DUMP, `${key}.py`), code);
    }
  });

  test("QCar mode keeps plain topics", () => {
    const code = generateEquationLawCode({ ...presetData("steering"), isQCarMode: true });
    expect(code).toContain("'/steer_cmd'");
    expect(code).not.toContain("/ws_");
  });

  test("errors produce a file that refuses to run", () => {
    const d = presetData("steering");
    d.equations = "steer = (1 +";
    const code = generateEquationLawCode(d);
    expect(code).toContain("raise SystemExit");
    expect(code).toMatch(/line 1:/);
  });

  test("duplicate input variables need a prefix", () => {
    const d = presetData("free");
    d.inputs = [newSource("odom"), { ...newSource("odom") }];
    expect(checkEquationLaw(d).errors.join("\n")).toMatch(/both provide 'odom_x'/);
    d.inputs[1].prefix = "lead_";
    expect(checkEquationLaw(d).errors.join("\n")).not.toMatch(/both provide/);
  });

  test("outputs must be set by the law and Twist fields not doubled", () => {
    const d = presetData("free");
    d.outputs = [
      { name: "nope", type: "Float32", topic: "/a" },
      { name: "y", type: "Twist.linear.x", topic: "/cmd_vel" },
      { name: "y", type: "Twist.linear.x", topic: "/cmd_vel" },
    ];
    const errs = checkEquationLaw(d).errors.join("\n");
    expect(errs).toMatch(/'nope' is never set/);
    expect(errs).toMatch(/both write Twist.linear.x/);
  });

  test("source variables", () => {
    expect(sourceVariables({ kind: "json", fields: "offset, fit.heading", prefix: "lane_" }).map((v) => v.name))
      .toEqual(["lane_offset", "lane_fit_heading"]);
    expect(sourceVariables({ kind: "odom", prefix: "odom_" }).map((v) => v.name))
      .toEqual(["odom_x", "odom_y", "odom_yaw", "odom_v", "odom_w"]);
  });
});
