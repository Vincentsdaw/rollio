import { describe, expect, it } from "vitest";
import { actionForInput } from "./controls";

const episodeKeyBindings = {
  triggerKey: "s",
  abortKey: "x",
};

describe("actionForInput", () => {
  it("maps debug, trigger and abort shortcuts", () => {
    expect(actionForInput("d", episodeKeyBindings)).toBe("toggle_debug");
    expect(actionForInput("s", episodeKeyBindings)).toBe("episode_trigger");
    expect(actionForInput("x", episodeKeyBindings)).toBe("episode_abort");
  });

  it("ignores unrelated keys", () => {
    expect(actionForInput("q", episodeKeyBindings)).toBeNull();
  });
});
