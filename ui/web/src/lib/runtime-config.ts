export type EpisodeKeyBindings = {
  triggerKey: string;
  abortKey: string;
};

export type AppMode = "collect" | "setup";

export interface UiRuntimeConfig {
  appMode: AppMode;
  controlWebsocketUrl: string;
  previewWebsocketUrl: string;
  episodeKeyBindings: EpisodeKeyBindings;
}

type LocationLike = Pick<Location, "protocol" | "host">;

type RawUiRuntimeConfig = {
  appMode?: unknown;
  controlWebsocketUrl?: unknown;
  previewWebsocketUrl?: unknown;
  episodeKeyBindings?: Partial<Record<keyof EpisodeKeyBindings, unknown>>;
};

function normalizeKey(
  label: keyof EpisodeKeyBindings,
  value: unknown,
): string {
  if (typeof value !== "string" || value.trim().length !== 1) {
    throw new Error(`runtime config "${label}" must be a single character`);
  }

  const normalized = value.trim().toLowerCase();
  if (normalized === "d" || normalized === "r") {
    throw new Error(
      `runtime config "${label}" conflicts with reserved shortcut "${normalized}"`,
    );
  }
  return normalized;
}

function isAbsoluteUrl(value: string): boolean {
  return /^[a-zA-Z][a-zA-Z\d+\-.]*:/.test(value);
}

function normalizeWebSocketProtocol(protocol: string): string {
  if (protocol === "https:") {
    return "wss:";
  }
  if (protocol === "http:") {
    return "ws:";
  }
  return protocol;
}

function browserWebSocketOrigin(location: LocationLike): string {
  return `${location.protocol === "https:" ? "wss:" : "ws:"}//${location.host}`;
}

export function resolveWebSocketUrl(
  websocketUrl: string,
  location: LocationLike = window.location,
): string {
  const trimmed = websocketUrl.trim();
  if (trimmed === "") {
    throw new Error('runtime config websocket url must be a non-empty string');
  }

  if (isAbsoluteUrl(trimmed)) {
    const resolved = new URL(trimmed);
    resolved.protocol = normalizeWebSocketProtocol(resolved.protocol);
    if (resolved.protocol !== "ws:" && resolved.protocol !== "wss:") {
      throw new Error('runtime config websocket url must use ws:// or wss://');
    }
    return resolved.toString();
  }

  return new URL(trimmed, browserWebSocketOrigin(location)).toString();
}

function requireString(label: string, value: unknown): string {
  if (typeof value !== "string" || value.trim() === "") {
    throw new Error(`runtime config "${label}" must be a non-empty string`);
  }
  return value;
}

function normalizeAppMode(value: unknown): AppMode {
  if (value == null) {
    return "collect";
  }
  if (typeof value !== "string") {
    throw new Error('runtime config "appMode" must be "collect" or "setup"');
  }
  const normalized = value.trim().toLowerCase();
  if (normalized === "collect" || normalized === "setup") {
    return normalized;
  }
  throw new Error('runtime config "appMode" must be "collect" or "setup"');
}

export function normalizeRuntimeConfig(
  config: RawUiRuntimeConfig,
  location: LocationLike = window.location,
): UiRuntimeConfig {
  const controlRaw = requireString("controlWebsocketUrl", config.controlWebsocketUrl);
  const previewRaw = requireString("previewWebsocketUrl", config.previewWebsocketUrl);

  const episodeKeyBindings = {
    triggerKey: normalizeKey("triggerKey", config.episodeKeyBindings?.triggerKey),
    abortKey: normalizeKey("abortKey", config.episodeKeyBindings?.abortKey),
  };

  const seen = new Set<string>();
  for (const key of Object.values(episodeKeyBindings)) {
    if (seen.has(key)) {
      throw new Error(`runtime config contains duplicate key binding "${key}"`);
    }
    seen.add(key);
  }

  return {
    appMode: normalizeAppMode(config.appMode),
    controlWebsocketUrl: resolveWebSocketUrl(controlRaw, location),
    previewWebsocketUrl: resolveWebSocketUrl(previewRaw, location),
    episodeKeyBindings,
  };
}

export async function loadRuntimeConfig(
  fetchImpl: typeof fetch = fetch,
  location: LocationLike = window.location,
  endpoint = "/api/runtime-config",
): Promise<UiRuntimeConfig> {
  const response = await fetchImpl(endpoint, {
    cache: "no-store",
    headers: {
      Accept: "application/json",
    },
  });

  if (!response.ok) {
    throw new Error(`failed to load runtime config: HTTP ${response.status}`);
  }

  const payload = (await response.json()) as RawUiRuntimeConfig;
  return normalizeRuntimeConfig(payload, location);
}
