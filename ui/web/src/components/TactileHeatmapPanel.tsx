import type {
  AggregatedTactileChannel,
  AggregatedTactilePoint,
} from "../lib/websocket";

export interface TactileHeatmapPanelProps {
  channel: AggregatedTactileChannel;
  scaleMaxN: number;
}

const MAP_WIDTH = 340;
const MAP_HEIGHT = 335;
const MAP_PADDING = 22;
const TAXEL_RADIUS = 24;

export function TactileHeatmapPanel({
  channel,
  scaleMaxN,
}: TactileHeatmapPanelProps) {
  const hasData = channel.sampleCount > 0 && channel.points.length > 0;
  const scaleMaximum = Math.max(scaleMaxN, 1e-6);
  const plotted = tactilePlotPositions(channel.points);
  const title = tactilePanelTitle(channel.name);

  return (
    <section className="panel sensor-panel sensor-panel--tactile">
      <header className="panel__header" title={channel.name}>
        <strong>{title}</strong>
        <span>{channel.points.length || channel.rows * channel.cols} points</span>
      </header>
      {!hasData ? (
        <div className="panel__empty">Waiting for data...</div>
      ) : (
        <>
          <div className="sensor-tactile__plot-row">
            <svg
              className="sensor-tactile__plot"
              viewBox={`0 0 ${MAP_WIDTH} ${MAP_HEIGHT}`}
              role="img"
              aria-label={`${title}, sensor-local force magnitude map`}
            >
              <rect
                className="sensor-tactile__plot-border"
                x="0.5"
                y="0.5"
                width={MAP_WIDTH - 1}
                height={MAP_HEIGHT - 1}
              />
              {plotted.map(({ point, x, y }) => {
                const normalized = clamp01(point.magnitude / scaleMaximum);
                const pointNumber = point.sourceIndex + 1;
                return (
                  <circle
                    key={point.sourceIndex}
                    className="sensor-tactile__taxel"
                    cx={x}
                    cy={y}
                    r={TAXEL_RADIUS}
                    fill={inferno(normalized)}
                    data-source-index={point.sourceIndex}
                    aria-label={`Point ${pointNumber}, force magnitude ${point.magnitude.toFixed(2)} newtons`}
                  >
                    <title>
                      {`Point ${pointNumber}: x=${point.position[0].toFixed(2)} mm, y=${point.position[1].toFixed(2)} mm, |F|=${point.magnitude.toFixed(2)} N`}
                    </title>
                  </circle>
                );
              })}
            </svg>

            <div className="sensor-tactile__colorbar" aria-label="Shared force scale">
              <span className="sensor-tactile__colorbar-max">
                {scaleMaximum.toFixed(2)}
              </span>
              <div className="sensor-tactile__colorbar-gradient" />
              <span className="sensor-tactile__colorbar-min">0.00</span>
              <span className="sensor-tactile__colorbar-label">|F| [N]</span>
            </div>
          </div>

          <div className="sensor-tactile__caption">
            {channel.points.length} points: sensor-local x→, y↑ [mm]; shared
            left/right scale
          </div>
        </>
      )}
    </section>
  );
}

type PlottedTactilePoint = {
  point: AggregatedTactilePoint;
  x: number;
  y: number;
};

/** Match visualize_mcap_episode.py: place every taxel directly from its stored
 * sensor-local X/Y and invert image Y so larger physical Y appears higher. */
function tactilePlotPositions(
  points: AggregatedTactilePoint[],
): PlottedTactilePoint[] {
  if (points.length === 0) return [];
  const xs = points.map((point) => point.position[0]);
  const ys = points.map((point) => point.position[1]);
  const xMin = Math.min(...xs);
  const xMax = Math.max(...xs);
  const yMin = Math.min(...ys);
  const yMax = Math.max(...ys);
  const xSpan = Math.max(xMax - xMin, 1e-9);
  const ySpan = Math.max(yMax - yMin, 1e-9);
  const displayWidth = MAP_WIDTH - 2 * MAP_PADDING;
  const displayHeight = MAP_HEIGHT - 2 * MAP_PADDING;

  return points.map((point) => ({
    point,
    x: MAP_PADDING + ((point.position[0] - xMin) / xSpan) * displayWidth,
    y: MAP_PADDING + ((yMax - point.position[1]) / ySpan) * displayHeight,
  }));
}

function tactilePanelTitle(name: string): string {
  const lower = name.toLowerCase();
  if (lower.includes("tactile_left")) return "PaXini tactile — left";
  if (lower.includes("tactile_right")) return "PaXini tactile — right";
  return `PaXini tactile — ${name}`;
}

function clamp01(value: number): number {
  if (!Number.isFinite(value) || value <= 0) return 0;
  if (value >= 1) return 1;
  return value;
}

/** Matplotlib inferno sampled at eleven evenly spaced stops. */
const INFERNO_STOPS: ReadonlyArray<[number, number, number]> = [
  [0, 0, 4],
  [22, 11, 57],
  [66, 10, 104],
  [106, 23, 110],
  [147, 38, 103],
  [188, 55, 84],
  [221, 81, 58],
  [243, 120, 25],
  [252, 165, 10],
  [246, 215, 70],
  [252, 255, 164],
];

function inferno(value: number): string {
  const scaled = clamp01(value) * (INFERNO_STOPS.length - 1);
  const lower = Math.floor(scaled);
  const upper = Math.min(lower + 1, INFERNO_STOPS.length - 1);
  const fraction = scaled - lower;
  const start = INFERNO_STOPS[lower];
  const end = INFERNO_STOPS[upper];
  const red = Math.round(start[0] + (end[0] - start[0]) * fraction);
  const green = Math.round(start[1] + (end[1] - start[1]) * fraction);
  const blue = Math.round(start[2] + (end[2] - start[2]) * fraction);
  return `rgb(${red}, ${green}, ${blue})`;
}
