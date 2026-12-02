export type CartesianPositionScales = [number, number, number];
export type CartesianBaseTransform = [
  number,
  number,
  number,
  number,
  number,
  number,
  number,
];

export function parseCartesianPositionScales(
  value: string,
): CartesianPositionScales | null {
  const values = value.split(",").map((part) => Number(part.trim()));
  if (
    values.length !== 3 ||
    values.some((scale) => !Number.isFinite(scale) || scale <= 0)
  ) {
    return null;
  }
  return values as CartesianPositionScales;
}

export function parseCartesianBaseTransform(
  value: string,
): CartesianBaseTransform | null {
  const parts = value.split(",").map((part) => part.trim());
  if (parts.some((part) => part.length === 0)) {
    return null;
  }
  const values = parts.map(Number);
  if (
    values.length !== 7 ||
    values.some((component) => !Number.isFinite(component)) ||
    values.slice(3).every((component) => component === 0)
  ) {
    return null;
  }
  return values as CartesianBaseTransform;
}

export function buildCartesianPairingCreateValue({
  leaderDevice,
  leaderChannelType,
  followerDevice,
  followerChannelType,
  transform,
  positionScales,
}: {
  leaderDevice: string;
  leaderChannelType: string;
  followerDevice: string;
  followerChannelType: string;
  transform: readonly number[];
  positionScales: readonly number[];
}): string {
  return `cartesian;${leaderDevice}|${leaderChannelType};${followerDevice}|${followerChannelType};cartesian_base_transform=${transform.join(",")};cartesian_position_scales=${positionScales.join(",")}`;
}

export function buildCartesianBaseTransformEdit(
  index: number,
  transform: readonly number[],
) {
  return {
    action: "setup_set_cartesian_base_transform" as const,
    index,
    value: transform.join(","),
  };
}
