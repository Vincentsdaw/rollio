import type { EpisodeKeyBindings } from "../runtime-config.js";
import type { CommandAction } from "./protocol.js";

type EpisodeCommandAction = Extract<
  CommandAction,
  "episode_trigger" | "episode_abort"
>;

export type UiInputAction =
  | "toggle_debug"
  | "cycle_renderer"
  | EpisodeCommandAction;

export function actionForInput(
  input: string,
  episodeKeyBindings: EpisodeKeyBindings,
): UiInputAction | null {
  const normalized = input.toLowerCase();
  if (normalized === "d") {
    return "toggle_debug";
  }
  if (normalized === "r") {
    return "cycle_renderer";
  }
  if (normalized === episodeKeyBindings.triggerKey) {
    return "episode_trigger";
  }
  if (normalized === episodeKeyBindings.abortKey) {
    return "episode_abort";
  }
  return null;
}
