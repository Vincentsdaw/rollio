import { useMemo } from "react";
import type { AggregatedImuChannel } from "../lib/websocket";

export interface SensorImuPanelProps {
  channel: AggregatedImuChannel;
  sampleRateHz?: number | null;
}

const AXIS_LABELS: readonly string[] = ["ax", "ay", "az", "gx", "gy", "gz"];
const ACCEL_AXIS_COLOR = "#6bc6ff";
const GYRO_AXIS_COLOR = "#f0c75e";
const SPARK_WIDTH = 140;
const SPARK_HEIGHT = 28;

export function SensorImuPanel({ channel, sampleRateHz }: SensorImuPanelProps) {
  const hasData = channel.sampleCount > 0;
  const formattedRate =
    typeof sampleRateHz === "number" && Number.isFinite(sampleRateHz)
      ? `${sampleRateHz.toFixed(0)} Hz`
      : null;

  return (
    <section className="panel sensor-panel sensor-panel--imu">
      <header className="panel__header">
        {channel.name} (IMU{formattedRate ? `, ${formattedRate}` : ""})
      </header>
      {!hasData ? (
        <div className="panel__empty">Waiting for data...</div>
      ) : (
        <div className="sensor-imu__grid">
          {AXIS_LABELS.map((label, index) => (
            <ImuAxisRow
              key={label}
              label={label}
              value={channel.latest[index] ?? 0}
              samples={channel.axes[index] ?? []}
              color={index < 3 ? ACCEL_AXIS_COLOR : GYRO_AXIS_COLOR}
            />
          ))}
        </div>
      )}
    </section>
  );
}

interface ImuAxisRowProps {
  label: string;
  value: number;
  samples: number[];
  color: string;
}

function ImuAxisRow({ label, value, samples, color }: ImuAxisRowProps) {
  const path = useMemo(() => buildSparklinePath(samples), [samples]);
  return (
    <div className="sensor-imu__row">
      <span className="sensor-imu__label">{label}</span>
      <span className="sensor-imu__value">{formatImuValue(value)}</span>
      <svg
        className="sensor-imu__sparkline"
        width={SPARK_WIDTH}
        height={SPARK_HEIGHT}
        viewBox={`0 0 ${SPARK_WIDTH} ${SPARK_HEIGHT}`}
        preserveAspectRatio="none"
      >
        <line
          x1={0}
          y1={SPARK_HEIGHT / 2}
          x2={SPARK_WIDTH}
          y2={SPARK_HEIGHT / 2}
          stroke="#22344f"
          strokeWidth={1}
        />
        {path ? (
          <polyline
            points={path}
            fill="none"
            stroke={color}
            strokeWidth={1.4}
          />
        ) : null}
      </svg>
    </div>
  );
}

function formatImuValue(value: number): string {
  if (!Number.isFinite(value)) return "n/a";
  const sign = value >= 0 ? " " : "";
  return `${sign}${value.toFixed(2)}`;
}

/**
 * Map the ring buffer to an SVG polyline `points` string. The y-axis
 * is centred on zero and rescaled to the absolute max so noise stays
 * visible without clipping spikes. Empty/all-zero series collapse to
 * `null` so callers skip rendering the polyline.
 */
function buildSparklinePath(samples: number[]): string | null {
  if (samples.length === 0) return null;
  let maxAbs = 0;
  for (const sample of samples) {
    const abs = Math.abs(sample);
    if (abs > maxAbs) maxAbs = abs;
  }
  if (maxAbs === 0) return null;
  const denominator = Math.max(samples.length - 1, 1);
  const points: string[] = [];
  for (let i = 0; i < samples.length; i++) {
    const x = (i / denominator) * SPARK_WIDTH;
    const normalised = samples[i] / maxAbs; // [-1, 1]
    const y = SPARK_HEIGHT / 2 - normalised * (SPARK_HEIGHT / 2 - 1);
    points.push(`${x.toFixed(1)},${y.toFixed(1)}`);
  }
  return points.join(" ");
}
