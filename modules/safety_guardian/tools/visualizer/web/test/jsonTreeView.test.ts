import assert from "node:assert/strict";
import test from "node:test";

import {
  collectJsonTreePaths,
  formatJsonScalar,
  jsonNodeLabel,
  jsonValueKind,
  shouldDefaultExpand,
  truncateJsonString,
} from "../src/charts/jsonTreeViewUtils";

test("jsonValueKind classifies values", () => {
  assert.equal(jsonValueKind(null), "null");
  assert.equal(jsonValueKind(true), "boolean");
  assert.equal(jsonValueKind(42), "number");
  assert.equal(jsonValueKind("text"), "string");
  assert.equal(jsonValueKind([]), "array");
  assert.equal(jsonValueKind({}), "object");
});

test("formatJsonScalar renders primitives", () => {
  assert.equal(formatJsonScalar(null), "null");
  assert.equal(formatJsonScalar(true), "true");
  assert.equal(formatJsonScalar(3.5), "3.5");
  assert.equal(formatJsonScalar("hello"), '"hello"');
});

test("truncateJsonString shortens long strings", () => {
  const long = "a".repeat(150);
  const truncated = truncateJsonString(long, 120);
  assert.ok(truncated.length < long.length + 10);
  assert.match(truncated, /…$/);
  assert.equal(truncateJsonString("short", 120), "short");
});

test("jsonNodeLabel formats array and object nodes", () => {
  assert.equal(jsonNodeLabel("items", [1, 2, 3]), "items  ·  length: 3");
  assert.equal(jsonNodeLabel(0, [1, 2]), "Item 0");
  assert.equal(jsonNodeLabel("root", { a: 1 }), "root  ·  keys: 1");
});

test("shouldDefaultExpand respects depth and large arrays", () => {
  assert.equal(shouldDefaultExpand(0, { a: 1 }), true);
  assert.equal(shouldDefaultExpand(1, { a: 1 }), true);
  assert.equal(shouldDefaultExpand(2, { a: 1 }), false);
  const largeArray = Array.from({ length: 25 }, (_, index) => index);
  assert.equal(shouldDefaultExpand(0, largeArray), false);
  assert.equal(shouldDefaultExpand(0, [1, 2, 3]), true);
});

test("collectJsonTreePaths gathers expandable paths", () => {
  const value = {
    schema: "v1",
    ego: { x: 1, samples: [1, 2, 3] },
  };
  const paths = collectJsonTreePaths(value);
  assert.ok(paths.includes("ego"));
  assert.ok(paths.includes("ego.samples"));
  assert.equal(paths.includes("schema"), false);
  assert.equal(paths.includes("ego.x"), false);
});
