import assert from "node:assert/strict";
import test from "node:test";
import { resolveRuntimeConfig } from "../src/runtime-config.js";

test("resolveRuntimeConfig falls back to the default control + preview endpoints", () => {
  const runtimeConfig = resolveRuntimeConfig([], {});
  assert.equal(runtimeConfig.appMode, "collect");
  assert.equal(runtimeConfig.controlWebsocketUrl, "ws://localhost:9091");
  assert.equal(runtimeConfig.previewWebsocketUrl, "ws://localhost:19090");
  assert.equal(runtimeConfig.asciiRendererId, "native-rust");
  assert.deepEqual(runtimeConfig.episodeKeyBindings, {
    triggerKey: "s",
    abortKey: "x",
  });
});

test("resolveRuntimeConfig prefers environment configuration", () => {
  const runtimeConfig = resolveRuntimeConfig([], {
    ROLLIO_UI_MODE: "setup",
    ROLLIO_CONTROL_WS: "ws://127.0.0.1:9999",
    ROLLIO_PREVIEW_WS: "ws://127.0.0.1:9911",
    ROLLIO_ASCII_RENDERER: "native-rust",
    ROLLIO_UI_TRIGGER_KEY: "a",
    ROLLIO_UI_ABORT_KEY: "v",
  });
  assert.equal(runtimeConfig.appMode, "setup");
  assert.equal(runtimeConfig.controlWebsocketUrl, "ws://127.0.0.1:9999");
  assert.equal(runtimeConfig.previewWebsocketUrl, "ws://127.0.0.1:9911");
  assert.equal(runtimeConfig.asciiRendererId, "native-rust");
  assert.equal(runtimeConfig.episodeKeyBindings.triggerKey, "a");
  assert.equal(runtimeConfig.episodeKeyBindings.abortKey, "v");
});

test("resolveRuntimeConfig lets CLI flags override environment values", () => {
  const runtimeConfig = resolveRuntimeConfig(
    [
      "--mode",
      "setup",
      "--control-ws",
      "ws://127.0.0.1:9921",
      "--preview-ws",
      "ws://127.0.0.1:9922",
      "--renderer",
      "ts-half-block",
      "--trigger-key",
      "j",
      "--abort-key",
      "i",
    ],
    {
      ROLLIO_CONTROL_WS: "ws://127.0.0.1:9999",
      ROLLIO_PREVIEW_WS: "ws://127.0.0.1:9911",
      ROLLIO_ASCII_RENDERER: "native-rust",
      ROLLIO_UI_TRIGGER_KEY: "a",
      ROLLIO_UI_ABORT_KEY: "v",
    },
  );
  assert.equal(runtimeConfig.appMode, "setup");
  assert.equal(runtimeConfig.controlWebsocketUrl, "ws://127.0.0.1:9921");
  assert.equal(runtimeConfig.previewWebsocketUrl, "ws://127.0.0.1:9922");
  assert.equal(runtimeConfig.asciiRendererId, "ts-half-block");
  assert.deepEqual(runtimeConfig.episodeKeyBindings, {
    triggerKey: "j",
    abortKey: "i",
  });
});

test("resolveRuntimeConfig accepts the native-rust-color preset", () => {
  const runtimeConfig = resolveRuntimeConfig([], {
    ROLLIO_ASCII_RENDERER: "native-rust-color",
  });
  assert.equal(runtimeConfig.asciiRendererId, "native-rust-color");
});
