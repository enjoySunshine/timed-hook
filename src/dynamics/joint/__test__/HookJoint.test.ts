import { describe, it, expect } from "vitest";
import Ajv from "ajv";

import { Vec2 } from "../../../common/Vec2";
import { BoxShape } from "../../../collision/shape/BoxShape";
import { World } from "../../World";
import { Body } from "../../Body";
import { HookJoint } from "../HookJoint";
import { Serializer } from "../../../serializer/index";
import schema from "../../../serializer/schema.json";

const GRAVITY = 10.0;
const SPREADER_SPEED = 1.2;
const BOX_HALF = 0.3;
const BOX_DENSITY = 1.0;
const BOX_MASS = 0.36;
const HOOK_GAP = 0.7;

/**
 * Positions accumulated over many steps can differ by a single ULP depending
 * on the exact order of the floating-point operations, while describing the
 * same physical trajectory. Velocities and short-horizon positions below are
 * still asserted bit for bit; this tolerance only covers long-horizon sums.
 */
const FP = 1e-12;

function near(actual: number, expected: number): void {
  expect(Math.abs(actual - expected)).to.be.lessThan(FP);
}

interface CraneSetup {
  world: World;
  spreader: Body;
  cargo: Body;
  loose: Body;
  joint: HookJoint | null;
}

/**
 * Build the crane yard: a kinematic spreader moving horizontally at constant
 * speed, a dynamic cargo box carried underneath it by an optional hook, and a
 * second, never-attached box falling from the side.
 */
function buildCrane(hz: number, hookDuration: number | null): CraneSetup {
  const world = new World({
    gravity: new Vec2(0, -GRAVITY),
  });
  world.setAllowSleeping(false);

  const shape = new BoxShape(BOX_HALF, BOX_HALF);
  const fixtureDef = { density: BOX_DENSITY, friction: 0 };

  // The spreader only travels horizontally, its vertical coordinate stays 4.
  const spreader = world.createBody({
    type: "kinematic",
    position: new Vec2(0, 4),
    linearVelocity: new Vec2(SPREADER_SPEED, 0),
  });
  spreader.createFixture(shape, fixtureDef);

  const cargo = world.createBody({
    type: "dynamic",
    position: new Vec2(0, 4 - HOOK_GAP),
    fixedRotation: true,
  });
  cargo.createFixture(shape, fixtureDef);

  const loose = world.createBody({
    type: "dynamic",
    position: new Vec2(6, 5),
    fixedRotation: true,
  });
  loose.createFixture(shape, fixtureDef);

  let joint: HookJoint | null = null;
  if (hookDuration !== null) {
    joint = new HookJoint({
      bodyA: spreader,
      bodyB: cargo,
      // The hook hangs from the spreader's center and grips the top side of
      // the cargo, keeping the cargo center 0.7 below the spreader center.
      localAnchorA: new Vec2(0, 0),
      localAnchorB: new Vec2(0, HOOK_GAP),
      hookDuration,
    });
    world.createJoint(joint);
  }

  return { world, spreader, cargo, loose, joint };
}

function run(world: World, hz: number, ticks: number): void {
  const dt = 1 / hz;
  for (let i = 0; i < ticks; i++) {
    world.step(dt);
  }
}

describe("HookJoint", function (): void {
  it("carries the cargo under the spreader for half a second at 60 Hz", function (): void {
    const { world, spreader, cargo, loose } = buildCrane(60, 0.5);

    run(world, 60, 1);
    expect(spreader.getPosition().x).to.equal(0.02);
    expect(cargo.getPosition().x).to.equal(0.02);
    expect(cargo.getPosition().y).to.equal(3.3);
    expect(cargo.getLinearVelocity().x).to.equal(1.2);

    expect(loose.getPosition().x).to.equal(6);
    expect(loose.getPosition().y).to.equal(4.997222222222222);
    expect(loose.getLinearVelocity().y).to.equal(-0.16666666666666666);

    run(world, 60, 29); // end of tick 30: still hooked
    expect(cargo.getPosition().x).to.equal(0.6000000000000002);
    expect(cargo.getPosition().y).to.equal(3.3);
    expect(cargo.getLinearVelocity().x).to.equal(1.2);
    expect(cargo.getLinearVelocity().y).to.equal(0);

    world.step(1 / 60); // tick 31: released
    expect(cargo.getPosition().x).to.equal(0.6200000000000002);
    expect(cargo.getPosition().y).to.equal(3.297222222222222);
    expect(cargo.getLinearVelocity().x).to.equal(1.2);
    expect(cargo.getLinearVelocity().y).to.equal(-0.16666666666666666);

    run(world, 60, 29); // end of tick 60
    near(cargo.getPosition().x, 1.200000000000001);
    near(cargo.getPosition().y, 2.008333333333336);
    expect(cargo.getLinearVelocity().x).to.equal(1.2);
    expect(cargo.getLinearVelocity().y).to.equal(-5.0);

    near(spreader.getPosition().x, 1.200000000000001);
    expect(spreader.getPosition().y).to.equal(4);

    expect(loose.getPosition().x).to.equal(6);
    expect(loose.getPosition().y).to.equal(-0.08333333333333692);
    expect(loose.getLinearVelocity().y).to.equal(-9.999999999999998);
  });

  it("releases at the half-second boundary, not a tick earlier", function (): void {
    const { world, joint } = buildCrane(60, 0.5);

    run(world, 60, 30);
    expect(joint).to.not.equal(null);
    expect(world.getJointCount()).to.equal(1);
    expect(joint!.isHooked()).to.equal(false);

    world.step(1 / 60);
    expect(world.getJointCount()).to.equal(0);
  });

  it("keeps the cargo hooked at tick 60 when the duration is two seconds", function (): void {
    const { world, cargo, joint } = buildCrane(60, 2);

    run(world, 60, 60);

    expect(world.getJointCount()).to.equal(1);
    expect(joint!.isHooked()).to.equal(true);
    near(cargo.getPosition().x, 1.200000000000001);
    expect(cargo.getPosition().y).to.equal(3.3);
    expect(cargo.getLinearVelocity().x).to.equal(1.2);
    expect(cargo.getLinearVelocity().y).to.equal(0);
  });

  it("lets an unhooked box fall straight down from its starting spot", function (): void {
    const { world, cargo } = buildCrane(60, null);

    run(world, 60, 30);

    expect(world.getJointCount()).to.equal(0);
    expect(cargo.getPosition().x).to.equal(0);
    expect(cargo.getPosition().y).to.equal(2.008333333333335);
    expect(cargo.getLinearVelocity().y).to.equal(-5.0);
  });

  it("uses the same half-second duration at 30 Hz and only changes the release tick", function (): void {
    const { world, cargo, joint } = buildCrane(30, 0.5);

    run(world, 30, 15); // end of tick 15: still hooked
    expect(joint!.isHooked()).to.equal(false);
    expect(world.getJointCount()).to.equal(1);
    expect(cargo.getPosition().x).to.equal(0.6);
    expect(cargo.getPosition().y).to.equal(3.3);

    world.step(1 / 30); // tick 16: released
    expect(world.getJointCount()).to.equal(0);
    near(cargo.getPosition().y, 3.288888888888889);
    expect(cargo.getLinearVelocity().y).to.equal(-0.3333333333333333);
    expect(cargo.getLinearVelocity().x).to.equal(1.2);

    run(world, 30, 14); // end of tick 30
    near(cargo.getPosition().x, 1.2);
    near(cargo.getPosition().y, 1.966666666666667);
    expect(cargo.getLinearVelocity().y).to.equal(-4.999999999999999);
  });

  it("round-trips a work order saved at tick 20 and finishes identically at tick 60", function (): void {
    const setup = buildCrane(60, 0.5);
    run(setup.world, 60, 20);

    const order = Serializer.toJson(setup.world);

    // The work order must validate against the schema that knows hook duration.
    const ajv = new Ajv();
    const validate = ajv.compile(schema);
    expect(validate(order)).to.equal(true);

    const restored: World = Serializer.fromJson(order);
    run(restored, 60, 40);

    const bodies: Body[] = [];
    for (let b = restored.getBodyList(); b; b = b.getNext()) {
      bodies.push(b);
    }

    const cargo = bodies.find((b) => Math.abs(b.getPosition().y - 2.008333333333336) < 1e-9 && b.isDynamic())!;
    const loose = bodies.find((b) => Math.abs(b.getPosition().x - 6) < 1e-12)!;

    near(cargo.getPosition().x, 1.200000000000001);
    near(cargo.getPosition().y, 2.008333333333336);
    expect(cargo.getLinearVelocity().y).to.equal(-5.0);
    expect(loose.getPosition().y).to.equal(-0.08333333333333692);

    // The box mass is recomputed from its density and must be unchanged.
    expect(cargo.getMass()).to.equal(BOX_MASS);

    // Density and friction travel through the work order as fixture data.
    const cargoFixture = cargo.getFixtureList()!;
    expect(cargoFixture.getDensity()).to.equal(BOX_DENSITY);
    expect(cargoFixture.getFriction()).to.equal(0);

    // No notes on the spreader or either box.
    for (const b of bodies) {
      expect(b.getUserData()).to.equal(null);
      for (let f = b.getFixtureList(); f; f = f.getNext()) {
        expect(f.getUserData()).to.equal(null);
      }
    }

    // The restored hook still carried its duration and elapsed time.
    expect(restored.getJointCount()).to.equal(0);
  });

  it("writes the hook duration and elapsed time into the work order", function (): void {
    const setup = buildCrane(60, 0.5);
    run(setup.world, 60, 20);

    const order = Serializer.toJson(setup.world);
    const hookEntry = order.find((entry: any) => entry.type === "hook-joint") as any;

    expect(hookEntry).to.not.equal(undefined);
    expect(hookEntry.hookDuration).to.equal(0.5);
    expect(hookEntry.hookElapsed).to.equal(20 / 60);
  });

  it("serializes an unlimited hook duration as null and restores it", function (): void {
    const world = new World({ gravity: new Vec2(0, -GRAVITY) });
    const shape = new BoxShape(BOX_HALF, BOX_HALF);
    const anchor = world.createBody({ type: "static" });
    anchor.createFixture(shape, BOX_DENSITY);
    const box = world.createBody({ type: "dynamic", position: new Vec2(0, 0), fixedRotation: true });
    box.createFixture(shape, BOX_DENSITY);

    const unlimited = new HookJoint({ bodyA: anchor, bodyB: box });
    world.createJoint(unlimited);
    expect(unlimited.getHookDuration()).to.equal(Infinity);

    const order = Serializer.toJson(world);
    const hookEntry = order.find((entry: any) => entry.type === "hook-joint") as any;
    expect(hookEntry.hookDuration).to.equal(null);

    const ajv = new Ajv();
    const validate = ajv.compile(schema);
    expect(validate(order)).to.equal(true);

    const restored = Serializer.fromJson(order);
    expect(restored.getJointCount()).to.equal(1);
    const restoredHook = restored.getJointList() as unknown as HookJoint;
    expect(restoredHook.getType()).to.equal(HookJoint.TYPE);
    expect(restoredHook.getHookDuration()).to.equal(Infinity);
  });
});
