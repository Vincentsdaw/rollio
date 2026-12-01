import { render, screen } from "@testing-library/react";
import { describe, expect, it } from "vitest";

import type { AggregatedTactileChannel } from "../lib/websocket";
import { TactileHeatmapPanel } from "./TactileHeatmapPanel";

const POSITIONS: Array<[number, number, number]> = [
  [10, 10, 0],
  [-10, 10, 0],
  [0, 20, 0],
  [0, 0, 0],
];

function channel(
  magnitudes: number[],
  name = "paxini/tactile_left",
): AggregatedTactileChannel {
  const maximum = Math.max(...magnitudes);
  return {
    kind: "tactile",
    name,
    rows: 2,
    cols: 2,
    points: magnitudes.map((magnitude, sourceIndex) => ({
      sourceIndex,
      position: POSITIONS[sourceIndex],
      magnitude,
    })),
    maxMagnitude: maximum,
    historyMax: maximum,
    lastTimestampUs: 123,
    sampleCount: 1,
  };
}

describe("TactileHeatmapPanel", () => {
  it("matches the offline panel's black zero-force inferno endpoint", () => {
    render(
      <TactileHeatmapPanel
        channel={channel([0, 0, 0, 0])}
        scaleMaxN={1}
      />,
    );

    expect(screen.getByText("PaXini tactile — left")).toBeTruthy();
    const circles = screen.getAllByLabelText(/force magnitude 0\.00 newtons/);
    expect(circles).toHaveLength(4);
    for (const circle of circles) {
      expect(circle.getAttribute("fill")).toBe("rgb(0, 0, 4)");
    }
  });

  it("places circles from sensor-local X/Y with positive Y upwards", () => {
    render(
      <TactileHeatmapPanel
        channel={channel([0, 0.1, 1.2, 5])}
        scaleMaxN={5}
      />,
    );

    const point1 = screen.getByLabelText(
      "Point 1, force magnitude 0.00 newtons",
    );
    const point2 = screen.getByLabelText(
      "Point 2, force magnitude 0.10 newtons",
    );
    const point3 = screen.getByLabelText(
      "Point 3, force magnitude 1.20 newtons",
    );
    const x1 = Number(point1.getAttribute("cx"));
    const x2 = Number(point2.getAttribute("cx"));
    const y1 = Number(point1.getAttribute("cy"));
    const y3 = Number(point3.getAttribute("cy"));

    expect(x2).toBeLessThan(x1);
    expect(y3).toBeLessThan(y1);
    expect(screen.getByText(/sensor-local x→, y↑ \[mm\]/)).toBeTruthy();
    expect(screen.getByLabelText("Shared force scale")).toBeTruthy();
  });

  it("uses one caller-provided scale for equal left and right colours", () => {
    render(
      <>
        <TactileHeatmapPanel channel={channel([1, 10, 0, 0])} scaleMaxN={10} />
        <TactileHeatmapPanel
          channel={channel([1, 1, 0, 0], "paxini/tactile_right")}
          scaleMaxN={10}
        />
      </>,
    );

    expect(screen.getByText("PaXini tactile — right")).toBeTruthy();
    const oneNewtonCircles = screen.getAllByLabelText(
      "Point 1, force magnitude 1.00 newtons",
    );
    expect(oneNewtonCircles).toHaveLength(2);
    expect(oneNewtonCircles[0].getAttribute("fill")).toBe(
      oneNewtonCircles[1].getAttribute("fill"),
    );
  });
});
