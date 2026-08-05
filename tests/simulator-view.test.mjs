import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import test from "node:test";
import ts from "typescript";

const source = await readFile(
  new URL("../app/simulator-view.ts", import.meta.url),
  "utf8",
);
const { outputText } = ts.transpileModule(source, {
  fileName: "simulator-view.ts",
  compilerOptions: {
    module: ts.ModuleKind.ESNext,
    target: ts.ScriptTarget.ES2022,
  },
});
const view = await import(
  `data:text/javascript;base64,${Buffer.from(outputText).toString("base64")}`
);

test("backing view makes the road vertical and reverse travel screen-down", () => {
  const origin = view.projectPointForView({ x: 0, y: 0 }, "backing");
  const forward = view.projectPointForView({ x: 1, y: 0 }, "backing");
  const reverse = view.projectPointForView({ x: -1, y: 0 }, "backing");
  const driverSide = view.projectPointForView({ x: 0, y: 1 }, "backing");

  assert.ok(forward.y > origin.y, "forward maps screen-up after y inversion");
  assert.ok(reverse.y < origin.y, "reverse maps screen-down after y inversion");
  assert.ok(
    driverSide.x < origin.x,
    "the driver's left remains screen-left",
  );

  assert.deepEqual(
    view.projectBoundsForView(
      { minX: 0, maxX: 38, minY: 0, maxY: 28 },
      "backing",
    ),
    { minX: -28, maxX: 0, minY: 0, maxY: 38 },
  );
});
