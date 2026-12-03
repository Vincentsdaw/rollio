/// Maximum number of camera tiles rendered side-by-side in **one** preview
/// row. Mirrors `rollio_types::config::MAX_PREVIEW_CAMERAS`.
///
/// Configuring more cameras than this no longer hides any tile — the grid
/// wraps onto additional rows (see {@link CameraGrid}). The constant only
/// caps the per-row column count so each tile keeps the requested 16:10
/// box without becoming unreadable.
export const MAX_PREVIEW_CAMERAS = 3;

/**
 * Resolve which camera channels to display, in stable order. Configured
 * channels appear first; any active-but-unconfigured channels are appended
 * so a freshly-discovered stream still appears.
 *
 * No truncation: callers are responsible for laying tiles out (the web /
 * terminal UIs wrap onto extra rows once a row already holds
 * {@link MAX_PREVIEW_CAMERAS} tiles).
 */
export function resolveCameraNames(
  configuredCameraNames: readonly string[],
  activeFrameNames: readonly string[],
): string[] {
  if (configuredCameraNames.length > 0) {
    const merged = [...configuredCameraNames];
    for (const name of activeFrameNames) {
      if (!merged.includes(name)) {
        merged.push(name);
      }
    }
    return merged;
  }

  if (activeFrameNames.length > 0) {
    return [...activeFrameNames];
  }

  return ["camera_0", "camera_1"];
}

const CAMERA_LABELS: Record<string, string> = {
  "third_person/color": "第三视角",
  "wrist_left/color": "左腕相机",
  "wrist_right/color": "右腕相机",
};

export function cameraLabel(name: string): string {
  return CAMERA_LABELS[name] ?? name;
}

// Both operator views share one encoder per camera on the dual PiPER station.
// Use the station's 4:3 capture size even when a tile is enlarged on a HiDPI screen.
export const PIPER_PREVIEW_SIZE = {width: 640, height: 480};
export function isPiperCameraSet(cameras: ReadonlyArray<{name: string}>): boolean {
  return cameras.length === 3 && Object.keys(CAMERA_LABELS).every(name => cameras.some(camera => camera.name === name));
}
