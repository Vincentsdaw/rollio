import assert from "node:assert/strict";
import test from "node:test";
import { actionForInput } from "../src/lib/controls.js";

const episodeKeyBindings = {
  triggerKey: "s",
  abortKey: "x",
};

test("actionForInput preserves debug and renderer shortcuts", () => {
  assert.equal(actionForInput("d", episodeKeyBindings), "toggle_debug");
  assert.equal(actionForInput("r", episodeKeyBindings), "cycle_renderer");
});

test("actionForInput maps trigger and abort", () => {
  assert.equal(actionForInput("s", episodeKeyBindings), "episode_trigger");
  assert.equal(actionForInput("x", episodeKeyBindings), "episode_abort");
});

test("actionForInput ignores unrelated keys", () => {
  assert.equal(actionForInput("q", episodeKeyBindings), null);
});
