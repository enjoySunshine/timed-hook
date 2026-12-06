/*
 * Planck.js
 *
 * Copyright (c) Erin Catto, Ali Shakhabi
 *
 * This source code is licensed under the MIT license found in the
 * LICENSE file in the root directory of this source tree.
 */

import { options } from "../../util/options";
import { SettingsInternal as Settings } from "../../Settings";
import { Vec2, Vec2Value } from "../../common/Vec2";
import { Rot } from "../../common/Rot";
import { Joint, JointOpt, JointDef } from "../Joint";
import { Body } from "../Body";
import { TimeStep } from "../Solver";

/** @internal */ const _ASSERT = typeof ASSERT === "undefined" ? false : ASSERT;
/** @internal */ const _CONSTRUCTOR_FACTORY = typeof CONSTRUCTOR_FACTORY === "undefined" ? false : CONSTRUCTOR_FACTORY;

/**
 * Floating-point tolerance, in seconds, for comparing accumulated hook time
 * with the configured duration. It is far smaller than a single step so the
 * hook can never release a tick early or late.
 * @internal
 */
const HOOK_TIME_EPSILON = 1e-9;

/**
 * Hook joint definition options.
 */
export interface HookJointOpt extends JointOpt {
  /**
   * The local anchor point relative to bodyA's origin. Defaults to the
   * spreader's origin.
   */
  localAnchorA?: Vec2Value;
  /**
   * The local anchor point relative to bodyB's origin. Defaults to the cargo's
   * origin.
   */
  localAnchorB?: Vec2Value;
  /**
   * How long the hook keeps the carried body attached, in seconds. Once the
   * world has stepped for this much time while the hook is attached, the joint
   * releases the carried body on the next step. `Infinity` keeps it attached
   * until the joint is destroyed explicitly.
   */
  hookDuration?: number;
  /**
   * Time the hook has already spent carrying the body, in seconds. This is
   * normally only used by the serializer to restore an in-progress hook.
   */
  hookElapsed?: number;
}

/**
 * Hook joint definition. The hook rides along with bodyA (the spreader) and
 * carries bodyB (the cargo) at a fixed offset directly below it.
 */
export interface HookJointDef extends JointDef, HookJointOpt {}

/** @internal */ const DEFAULTS = {
  hookDuration: Infinity,
  hookElapsed: 0.0,
};

declare module "./HookJoint" {
  /** @hidden @deprecated Use new keyword. */
  // @ts-expect-error
  function HookJoint(def: HookJointDef): HookJoint;
  /** @hidden @deprecated Use new keyword. */
  // @ts-expect-error
  function HookJoint(def: HookJointOpt, bodyA: Body, bodyB: Body): HookJoint;
}

/**
 * A hook joint carries a dynamic body (bodyB, the cargo) underneath another
 * body (bodyA, the spreader). While attached, the cargo follows the spreader
 * exactly: its anchor point keeps the same relative offset and its linear
 * velocity matches the spreader's, so gravity does not move it. When the
 * configured {@link HookJoint.setHookDuration hook duration} elapses, the world
 * releases the cargo by destroying the joint; the cargo keeps the horizontal
 * velocity it inherited from the spreader and then falls freely.
 *
 * bodyA is typically a kinematic body driven at a constant horizontal speed.
 */
// @ts-expect-error
export class HookJoint extends Joint {
  static TYPE = "hook-joint" as const;

  /** @internal */ m_type: "hook-joint";
  /** @internal */ m_localAnchorA: Vec2;
  /** @internal */ m_localAnchorB: Vec2;

  /** @internal */ m_hookDuration: number;
  /** @internal */ m_hookElapsed: number;

  /** @internal */ m_impulse: Vec2;

  // Solver temp
  /** @internal */ m_rA: Vec2;
  /** @internal */ m_rB: Vec2;
  /** @internal */ m_localCenterA: Vec2;
  /** @internal */ m_localCenterB: Vec2;
  /** @internal */ m_invMassA: number;
  /** @internal */ m_invMassB: number;

  constructor(def: HookJointDef);
  constructor(def: HookJointOpt, bodyA: Body, bodyB: Body);
  constructor(def: HookJointDef | HookJointOpt, bodyA?: Body, bodyB?: Body) {
    // @ts-ignore
    if (_CONSTRUCTOR_FACTORY && !(this instanceof HookJoint)) {
      return new HookJoint(def, bodyA, bodyB);
    }

    def = options(def, DEFAULTS);
    super(def, bodyA, bodyB);
    bodyA = this.m_bodyA;
    bodyB = this.m_bodyB;

    this.m_type = HookJoint.TYPE;

    this.m_localAnchorA = Vec2.clone(def.localAnchorA || Vec2.zero());
    this.m_localAnchorB = Vec2.clone(def.localAnchorB || Vec2.zero());

    this.m_hookDuration = Number.isFinite(def.hookDuration) ? def.hookDuration : Infinity;
    this.m_hookElapsed = Number.isFinite(def.hookElapsed) ? def.hookElapsed : 0.0;

    this.m_impulse = Vec2.zero();

    this.m_rA = Vec2.zero();
    this.m_rB = Vec2.zero();
    this.m_localCenterA = Vec2.zero();
    this.m_localCenterB = Vec2.zero();
    this.m_invMassA = 0.0;
    this.m_invMassB = 0.0;
  }

  /** @hidden */
  _serialize(): object {
    return {
      type: this.m_type,
      bodyA: this.m_bodyA,
      bodyB: this.m_bodyB,
      collideConnected: this.m_collideConnected,

      localAnchorA: this.m_localAnchorA,
      localAnchorB: this.m_localAnchorB,

      // JSON has no Infinity; an unlimited hook is written as null and the
      // constructor restores it to Infinity.
      hookDuration: Number.isFinite(this.m_hookDuration) ? this.m_hookDuration : null,
      hookElapsed: this.m_hookElapsed,
    };
  }

  /** @hidden */
  static _deserialize(data: any, world: any, restore: any): HookJoint {
    data = { ...data };
    data.bodyA = restore(Body, data.bodyA, world);
    data.bodyB = restore(Body, data.bodyB, world);
    const joint = new HookJoint(data);
    return joint;
  }

  /** @hidden */
  _reset(def: Partial<HookJointDef>): void {
    if (def.localAnchorA) {
      this.m_localAnchorA.setVec2(def.localAnchorA);
    }
    if (def.localAnchorB) {
      this.m_localAnchorB.setVec2(def.localAnchorB);
    }
    if (Number.isFinite(def.hookDuration)) {
      this.m_hookDuration = def.hookDuration as number;
    }
    if (Number.isFinite(def.hookElapsed)) {
      this.m_hookElapsed = def.hookElapsed as number;
    }
  }

  /**
   * The local anchor point relative to bodyA's origin.
   */
  getLocalAnchorA(): Vec2 {
    return this.m_localAnchorA;
  }

  /**
   * The local anchor point relative to bodyB's origin.
   */
  getLocalAnchorB(): Vec2 {
    return this.m_localAnchorB;
  }

  /**
   * Set how long the hook keeps carrying the body, in seconds. Pass
   * `Infinity` to keep the cargo attached until the joint is destroyed.
   */
  setHookDuration(duration: number): void {
    if (_ASSERT) console.assert(Number.isFinite(duration) || duration === Infinity, "invalid hook duration");
    if (_ASSERT) console.assert(duration >= 0.0);
    this.m_hookDuration = duration;
  }

  /**
   * Get the configured hook duration, in seconds.
   */
  getHookDuration(): number {
    return this.m_hookDuration;
  }

  /**
   * Get how long the hook has already carried the body, in seconds.
   */
  getHookElapsed(): number {
    return this.m_hookElapsed;
  }

  /**
   * Whether the hook still has time left before it releases the cargo.
   */
  isHooked(): boolean {
    // The elapsed time is accumulated step by step and can land one ULP short
    // of the duration at the exact release tick; compare with a tolerance that
    // is still orders of magnitude below one step's duration.
    return this.m_hookElapsed < this.m_hookDuration - HOOK_TIME_EPSILON;
  }

  /**
   * Advance the hook timer. Called by the world once per completed step.
   *
   * @internal
   */
  _advanceHook(dt: number): void {
    this.m_hookElapsed += dt;
  }

  /**
   * Get the anchor point on bodyA in world coordinates.
   */
  getAnchorA(): Vec2 {
    return this.m_bodyA.getWorldPoint(this.m_localAnchorA);
  }

  /**
   * Get the anchor point on bodyB in world coordinates.
   */
  getAnchorB(): Vec2 {
    return this.m_bodyB.getWorldPoint(this.m_localAnchorB);
  }

  /**
   * Get the reaction force on bodyB at the joint anchor in Newtons.
   */
  getReactionForce(inv_dt: number): Vec2 {
    return Vec2.mulNumVec2(inv_dt, this.m_impulse);
  }

  /**
   * Get the reaction torque on bodyB in N*m.
   */
  getReactionTorque(_inv_dt: number): number {
    return 0.0;
  }

  initVelocityConstraints(step: TimeStep): void {
    this.m_localCenterA = this.m_bodyA.m_sweep.localCenter;
    this.m_localCenterB = this.m_bodyB.m_sweep.localCenter;
    this.m_invMassA = this.m_bodyA.m_invMass;
    this.m_invMassB = this.m_bodyB.m_invMass;

    const aA = this.m_bodyA.c_position.a;
    const aB = this.m_bodyB.c_position.a;

    const qA = Rot.neo(aA);
    const qB = Rot.neo(aB);

    this.m_rA = Rot.mulVec2(qA, Vec2.sub(this.m_localAnchorA, this.m_localCenterA));
    this.m_rB = Rot.mulVec2(qB, Vec2.sub(this.m_localAnchorB, this.m_localCenterB));

    this.m_impulse.setZero();
  }

  solveVelocityConstraints(_step: TimeStep): void {
    const vA = this.m_bodyA.c_velocity.v;
    const wA = this.m_bodyA.c_velocity.w;
    const vB = this.m_bodyB.c_velocity.v;
    const wB = this.m_bodyB.c_velocity.w;

    // Velocity of the spreader anchor point.
    const vpA = Vec2.addCrossNumVec2(vA, wA, this.m_rA);

    // The cargo rides along with the spreader exactly. Its center velocity is
    // chosen so its anchor point matches the spreader anchor velocity:
    // vpB = vB + cross(wB, rB) = vpA  =>  vB = vpA - cross(wB, rB).
    // With fixed rotation (the default for cargo) wB is zero, so the cargo
    // simply inherits the spreader's anchor velocity. The spreader itself has
    // zero inverse mass and is never touched, so gravity accumulated on the
    // cargo earlier in the step is fully overridden here.
    const nextVB = Vec2.sub(vpA, Vec2.crossNumVec2(wB, this.m_rB));

    // Track the corrective impulse for getReactionForce reporting.
    const deltaV = Vec2.sub(nextVB, vB);
    this.m_impulse.addMul(this.m_invMassB === 0.0 ? 0.0 : 1.0 / this.m_invMassB, deltaV);

    vB.setVec2(nextVB);
    this.m_bodyB.c_velocity.v = vB;
  }

  /**
   * This returns true when the two anchor points already coincide within
   * tolerance.
   */
  solvePositionConstraints(_step: TimeStep): boolean {
    const cA = this.m_bodyA.c_position.c;
    const aA = this.m_bodyA.c_position.a;
    const cB = this.m_bodyB.c_position.c;
    const aB = this.m_bodyB.c_position.a;

    const qA = Rot.neo(aA);
    const qB = Rot.neo(aB);

    const rA = Rot.mulVec2(qA, Vec2.sub(this.m_localAnchorA, this.m_localCenterA));
    const rB = Rot.mulVec2(qB, Vec2.sub(this.m_localAnchorB, this.m_localCenterB));

    const anchorA = Vec2.combine(1, cA, 1, rA);
    const anchorB = Vec2.combine(1, cB, 1, rB);
    const C = Vec2.sub(anchorB, anchorA);

    const positionError = C.length();

    // Only the carried (dynamic) body is corrected; bodyA keeps its position.
    cB.sub(C);
    this.m_bodyB.c_position.c = cB;

    return positionError <= Settings.linearSlop;
  }
}
