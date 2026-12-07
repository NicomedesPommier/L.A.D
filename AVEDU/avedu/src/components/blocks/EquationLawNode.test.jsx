import React from "react";
import { render, screen, fireEvent } from "@testing-library/react";
import { ReactFlowProvider } from "@xyflow/react";
import EquationLawNode from "./EquationLawNode";
import { presetData } from "./ros2-helpers/equation_law";

// Same as defaultDataFor("equationLaw") — index.js pulls in three.js, which Jest cannot load.
const defaultDataFor = () => ({ inputType: "equationLaw", ...presetData("steering") });

const renderNode = (data) => {
  const onChange = jest.fn();
  render(
    <ReactFlowProvider>
      <EquationLawNode id="n1" data={{ ...data, onChange }} />
    </ReactFlowProvider>
  );
  return onChange;
};

test("renders the steering preset with sliders, rendered math and a preview", () => {
  renderNode(defaultDataFor("equationLaw"));
  expect(screen.getByText(/Equation Law/)).toBeInTheDocument();
  expect(screen.getByText("kff")).toBeInTheDocument();                 // parameter row
  expect(screen.getByText(/steer = direction · \(ff \+ fb\)/)).toBeInTheDocument();
  expect(screen.getByText(/Bold: what's published/)).toBeInTheDocument();
});

test("a new name in the law becomes a parameter and is saved to the node", () => {
  const onChange = renderNode(defaultDataFor("equationLaw"));
  const editor = screen.getByDisplayValue(/steer = direction/);
  fireEvent.change(editor, { target: { value: editor.value + "\nsteer = steer * k_new" } });
  expect(screen.getByText("k_new")).toBeInTheDocument();
  const last = onChange.mock.calls[onChange.mock.calls.length - 1][1];
  expect(last.inputType).toBe("equationLaw");
  expect(last.equations).toContain("k_new");
});

test("shows line errors", () => {
  renderNode(defaultDataFor("equationLaw"));
  const editor = screen.getByDisplayValue(/steer = direction/);
  fireEvent.change(editor, { target: { value: "steer = (cte +" } });
  expect(screen.getByText(/line 1:/)).toBeInTheDocument();
});
