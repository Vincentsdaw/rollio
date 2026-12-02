import type { EpisodeKeyBindings } from "./runtime-config";
import type { CommandAction } from "./protocol";

type EpisodeCommandAction = Extract<
  CommandAction,
  "episode_trigger" | "episode_abort"
>;

export type UiInputAction = "toggle_debug" | EpisodeCommandAction;

export function actionForInput(
  input: string,
  episodeKeyBindings: EpisodeKeyBindings,
): UiInputAction | null {
  const normalized = input.toLowerCase();
  if (normalized === "d") {
    return "toggle_debug";
  }
  if (normalized === episodeKeyBindings.triggerKey) {
    return "episode_trigger";
  }
  if (normalized === episodeKeyBindings.abortKey) {
    return "episode_abort";
  }
  return null;
}
