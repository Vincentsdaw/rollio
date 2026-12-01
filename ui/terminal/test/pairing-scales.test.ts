import assert from "node:assert/strict";
import test from "node:test";
import {
  buildCartesianBaseTransformEdit,
  buildCartesianPairingCreateValue,
  parseCartesianBaseTransform,
  parseCartesianPositionScales,
} from "../src/lib/pairing.js";

test("parseCartesianPositionScales accepts exactly three positive finite values", () => {
  assert.deepEqual(parseCartesianPositionScales("0.5, 1.5,2"), [0.5, 1.5, 2]);
  assert.equal(parseCartesianPositionScales("1,2"), null);
  assert.equal(parseCartesianPositionScales("1,0,2"), null);
  assert.equal(parseCartesianPositionScales("1,Infinity,2"), null);
});

test("parseCartesianBaseTransform accepts seven finite values with a nonzero quaternion", () => {
  assert.deepEqual(parseCartesianBaseTransform("1, 0,-1,0,0,2,2"), [
    1, 0, -1, 0, 0, 2, 2,
  ]);
  assert.equal(parseCartesianBaseTransform("1,0,-1"), null);
  assert.equal(parseCartesianBaseTransform("1,0,-1,0,0,,1"), null);
  assert.equal(parseCartesianBaseTransform("1,0,-1,0,0,NaN,1"), null);
  assert.equal(parseCartesianBaseTransform("1,0,-1,0,0,0,0"), null);
});

test("Cartesian terminal helpers encode create payloads and edit actions", () => {
  const transform = [1, 0, -1, 0, 0, 2, 2] as const;
  assert.equal(
    buildCartesianPairingCreateValue({
      leaderDevice: "leader",
      leaderChannelType: "arm",
      followerDevice: "follower",
      followerChannelType: "arm",
      transform,
      positionScales: [0.5, 1.5, 2],
    }),
    "cartesian;leader|arm;follower|arm;cartesian_base_transform=1,0,-1,0,0,2,2;cartesian_position_scales=0.5,1.5,2",
  );
  assert.deepEqual(buildCartesianBaseTransformEdit(3, transform), {
    action: "setup_set_cartesian_base_transform",
    index: 3,
    value: "1,0,-1,0,0,2,2",
  });
});
