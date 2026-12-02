import {
  defaultAsciiRendererId,
  isAsciiRendererId,
  type AsciiRendererId,
} from "./lib/renderers/index.js";

export type EpisodeKeyBindings = {
  triggerKey: string;
  abortKey: string;
};

export type AppMode = "collect" | "setup";

export type UiRuntimeConfig = {
  appMode: AppMode;
  controlWebsocketUrl: string;
  previewWebsocketUrl: string;
  asciiRendererId: AsciiRendererId;
  episodeKeyBindings: EpisodeKeyBindings;
};

const DEFAULT_CONTROL_WS_URL = "ws://localhost:9091";
const DEFAULT_PREVIEW_WS_URL = "ws://localhost:19090";
const DEFAULT_APP_MODE: AppMode = "collect";
const DEFAULT_TRIGGER_KEY = "s";
const DEFAULT_ABORT_KEY = "x";

function takeFlagValue(argv: string[], flagNames: string[]): string | undefined {
  for (let idx = 0; idx < argv.length; idx += 1) {
    const arg = argv[idx];
    for (const flagName of flagNames) {
      if (arg === flagName) {
        return argv[idx + 1];
      }
      if (arg.startsWith(`${flagName}=`)) {
        return arg.slice(flagName.length + 1);
      }
    }
  }

  return undefined;
}

export function resolveRuntimeConfig(
  argv: string[] = process.argv.slice(2),
  env: NodeJS.ProcessEnv = process.env,
): UiRuntimeConfig {
  const cliMode = takeFlagValue(argv, ["--mode"]);
  const cliControlWs = takeFlagValue(argv, ["--control-ws", "--control-websocket-url"]);
  const cliPreviewWs = takeFlagValue(argv, ["--preview-ws", "--preview-websocket-url"]);
  const cliRenderer = takeFlagValue(argv, ["--renderer", "--ascii-renderer"]);
  const cliTriggerKey = takeFlagValue(argv, ["--trigger-key"]);
  const cliAbortKey = takeFlagValue(argv, ["--abort-key"]);
  const selectedMode = cliMode?.trim().toLowerCase() || env.ROLLIO_UI_MODE?.trim().toLowerCase();
  const appMode: AppMode = selectedMode === "setup" ? "setup" : DEFAULT_APP_MODE;
  const controlWebsocketUrl =
    cliControlWs?.trim() || env.ROLLIO_CONTROL_WS?.trim() || DEFAULT_CONTROL_WS_URL;
  const previewWebsocketUrl =
    cliPreviewWs?.trim() || env.ROLLIO_PREVIEW_WS?.trim() || DEFAULT_PREVIEW_WS_URL;
  const selectedRenderer = cliRenderer?.trim() || env.ROLLIO_ASCII_RENDERER?.trim();
  const asciiRendererId =
    selectedRenderer && isAsciiRendererId(selectedRenderer)
      ? selectedRenderer
      : defaultAsciiRendererId();
  const episodeKeyBindings = {
    triggerKey:
      cliTriggerKey?.trim().toLowerCase() ||
      env.ROLLIO_UI_TRIGGER_KEY?.trim().toLowerCase() ||
      DEFAULT_TRIGGER_KEY,
    abortKey:
      cliAbortKey?.trim().toLowerCase() ||
      env.ROLLIO_UI_ABORT_KEY?.trim().toLowerCase() ||
      DEFAULT_ABORT_KEY,
  };

  return {
    appMode,
    controlWebsocketUrl,
    previewWebsocketUrl,
    asciiRendererId,
    episodeKeyBindings,
  };
}
