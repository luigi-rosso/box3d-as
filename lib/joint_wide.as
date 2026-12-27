// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT
// Spherical joints with no spring, motor or limit, four at a time, bit for bit the scalar kernels in
// lib/spherical_joint.as. T is v128, generic only so a build without SIMD never compiles it.

import { FLT_MAX, FLT_MIN } from "./core";
import { b3BodyState, b3StateAddress, b3_dynamicFlag } from "./body";
import { b3JointSim, b3SphericalJointSim } from "./joint";
import { b3Vec3 } from "./math_functions";
import { b3FloatW4, b3TransposeL } from "./simd";
import { b3StepContext } from "./solver";
import { b3SphericalAngularImpulse } from "./spherical_joint";
import { b3_sphericalJoint } from "./types";
import { Vec3V, add, cross, dot3, mul, mulAdd, rotate, sub } from "./vec3_wide";

// The joints of a color in fours; the last group may hold fewer
export const B3_JOINT_GROUP: i32 = 4;

export struct b3JointGroup {
	// Solved by the wide kernels; false leaves the joints to the scalar ones
	wide: bool = false;

	joints: FixedArray<usize, 4>;
	statesA: FixedArray<usize, 4>;
	statesB: FixedArray<usize, 4>;

	invMassA: b3FloatW4;
	invMassB: b3FloatW4;
	invIA: FixedArray<b3FloatW4, 9>;
	invIB: FixedArray<b3FloatW4, 9>;
	frameA: FixedArray<b3FloatW4, 3>;
	frameB: FixedArray<b3FloatW4, 3>;
	deltaCenter: FixedArray<b3FloatW4, 3>;
	angularImpulse: FixedArray<b3FloatW4, 3>;
	biasRate: b3FloatW4;
	massScale: b3FloatW4;
	impulseScale: b3FloatW4;
	linearImpulse: FixedArray<b3FloatW4, 3>;

	// Fixed until the next position update, so relax leaves them for the warm start and solve after it
	rA: FixedArray<b3FloatW4, 3>;
	rB: FixedArray<b3FloatW4, 3>;
	separation: FixedArray<b3FloatW4, 3>;
	// The adjugate xx, yy, zz, xy, xz, yz and one over the determinant, NaN when it is singular
	inverse: FixedArray<b3FloatW4, 7>;
}

const JG_JOINTS = offsetof<b3JointGroup>("joints");
const JG_STATESA = offsetof<b3JointGroup>("statesA");
const JG_STATESB = offsetof<b3JointGroup>("statesB");
const JG_INVMASSA = offsetof<b3JointGroup>("invMassA");
const JG_INVMASSB = offsetof<b3JointGroup>("invMassB");
const JG_INVIA = offsetof<b3JointGroup>("invIA");
const JG_INVIB = offsetof<b3JointGroup>("invIB");
const JG_FRAMEA = offsetof<b3JointGroup>("frameA");
const JG_FRAMEB = offsetof<b3JointGroup>("frameB");
const JG_DELTACENTER = offsetof<b3JointGroup>("deltaCenter");
const JG_ANGULARIMPULSE = offsetof<b3JointGroup>("angularImpulse");
const JG_BIASRATE = offsetof<b3JointGroup>("biasRate");
const JG_MASSSCALE = offsetof<b3JointGroup>("massScale");
const JG_IMPULSESCALE = offsetof<b3JointGroup>("impulseScale");
const JG_LINEARIMPULSE = offsetof<b3JointGroup>("linearImpulse");
const JG_RA = offsetof<b3JointGroup>("rA");
const JG_RB = offsetof<b3JointGroup>("rB");
const JG_SEPARATION = offsetof<b3JointGroup>("separation");
const JG_INVERSE = offsetof<b3JointGroup>("inverse");

const JS_V = offsetof<b3BodyState>("linearVelocity");
const JS_W = offsetof<b3BodyState>("angularVelocity");
const JS_DP = offsetof<b3BodyState>("deltaPosition");
const JS_DQ = offsetof<b3BodyState>("deltaRotation");
const JS_FLAGS = offsetof<b3BodyState>("flags");

@inline function loadVec<T>(p: usize): Vec3V<T> {
	return Vec3V<T>(v128.load(p), v128.load(p + 16), v128.load(p + 32));
}

@inline function storeVec<T>(p: usize, v: Vec3V<T>): void {
	v128.store(p, v.x);
	v128.store(p + 16, v.y);
	v128.store(p + 32, v.z);
}

@inline function storeLane(p: usize, v: b3Vec3): void {
	store<f32>(p, v.x);
	store<f32>(p + 16, v.y);
	store<f32>(p + 32, v.z);
}

// The matrix at p times v
@inline function mulMV<T>(p: usize, v: Vec3V<T>): Vec3V<T> {
	return rotate(loadVec<T>(p), loadVec<T>(p + 48), loadVec<T>(p + 96), v.x, v.y, v.z);
}

@inline function addVec<T>(a: Vec3V<T>, b: Vec3V<T>): Vec3V<T> {
	return Vec3V<T>(add(a.x, b.x), add(a.y, b.y), add(a.z, b.z));
}

@inline function subVec<T>(a: Vec3V<T>, b: Vec3V<T>): Vec3V<T> {
	return Vec3V<T>(sub(a.x, b.x), sub(a.y, b.y), sub(a.z, b.z));
}

@inline function scale<T>(s: T, a: Vec3V<T>): Vec3V<T> {
	return Vec3V<T>(mul(s, a.x), mul(s, a.y), mul(s, a.z));
}

struct RowV<T> {
	v: Vec3V<T>;
	w: T;
}

// One row of the four states listed at p
@inline function gatherStates<T>(p: usize, offset: usize): RowV<T> {
	let c = b3TransposeL<T>(
		v128.load(load<usize>(p) + offset),
		v128.load(load<usize>(p + 4) + offset),
		v128.load(load<usize>(p + 8) + offset),
		v128.load(load<usize>(p + 12) + offset)
	);
	let r: RowV<T>;
	r.v = Vec3V<T>(c.c0, c.c1, c.c2);
	r.w = c.c3;
	return r;
}

@inline function storeState<T>(state: usize, v: T, w: T): void {
	if ((load<u32>(state + JS_FLAGS) & b3_dynamicFlag) != 0) {
		v128.store(state + JS_V, v);
		v128.store(state + JS_W, w);
	}
}

@inline function scatterStates<T>(p: usize, v: Vec3V<T>, w: Vec3V<T>): void {
	let zero = f32x4.splat(0.0);
	let a = b3TransposeL<T>(v.x, v.y, v.z, zero);
	let b = b3TransposeL<T>(w.x, w.y, w.z, zero);
	storeState<T>(load<usize>(p), a.c0, b.c0);
	storeState<T>(load<usize>(p + 4), a.c1, b.c1);
	storeState<T>(load<usize>(p + 8), a.c2, b.c2);
	storeState<T>(load<usize>(p + 12), a.c3, b.c3);
}

@inline function rotateByQuat<T>(q: RowV<T>, v: Vec3V<T>): Vec3V<T> {
	return mulAdd(v, f32x4.splat(2.0), cross(q.v, mulAdd(cross(q.v, v), q.w, v)));
}

// What depends on the positions
function updateGeometry<T>(group: usize): void {
	let rA = rotateByQuat(gatherStates<T>(group + JG_STATESA, JS_DQ), loadVec<T>(group + JG_FRAMEA));
	let rB = rotateByQuat(gatherStates<T>(group + JG_STATESB, JS_DQ), loadVec<T>(group + JG_FRAMEB));
	storeVec(group + JG_RA, rA);
	storeVec(group + JG_RB, rB);

	let dcA = gatherStates<T>(group + JG_STATESA, JS_DP).v;
	let dcB = gatherStates<T>(group + JG_STATESB, JS_DP).v;
	storeVec(
		group + JG_SEPARATION,
		addVec(addVec(subVec(dcB, dcA), subVec(rB, rA)), loadVec<T>(group + JG_DELTACENTER))
	);

	// b3SolvePointConstraint up to its right hand side
	let aX = loadVec<T>(group + JG_INVIA);
	let aY = loadVec<T>(group + JG_INVIA + 48);
	let aZ = loadVec<T>(group + JG_INVIA + 96);
	let bX = loadVec<T>(group + JG_INVIB);
	let bY = loadVec<T>(group + JG_INVIB + 48);
	let bZ = loadVec<T>(group + JG_INVIB + 96);

	let axy = sub(mul(rA.z, aY.y), mul(rA.y, aZ.y));
	let axz = sub(mul(rA.z, aY.z), mul(rA.y, aZ.z));
	let ay = subVec(scale(rA.x, aZ), scale(rA.z, aX));
	let az = subVec(scale(rA.y, aX), scale(rA.x, aY));
	let bxy = sub(mul(rB.z, bY.y), mul(rB.y, bZ.y));
	let bxz = sub(mul(rB.z, bY.z), mul(rB.y, bZ.z));
	let by = subVec(scale(rB.x, bZ), scale(rB.z, bX));
	let bz = subVec(scale(rB.y, bX), scale(rB.x, bY));

	let m = add(v128.load(group + JG_INVMASSA), v128.load(group + JG_INVMASSB));
	let kxx = add(add(sub(mul(axy, rA.z), mul(axz, rA.y)), sub(mul(bxy, rB.z), mul(bxz, rB.y))), m);
	let kyy = add(add(sub(mul(ay.z, rA.x), mul(ay.x, rA.z)), sub(mul(by.z, rB.x), mul(by.x, rB.z))), m);
	let kzz = add(add(sub(mul(az.x, rA.y), mul(az.y, rA.x)), sub(mul(bz.x, rB.y), mul(bz.y, rB.x))), m);
	let kxy = add(sub(mul(ay.y, rA.z), mul(ay.z, rA.y)), sub(mul(by.y, rB.z), mul(by.z, rB.y)));
	let kxz = add(sub(mul(az.y, rA.z), mul(az.z, rA.y)), sub(mul(bz.y, rB.z), mul(bz.z, rB.y)));
	let kyz = add(sub(mul(az.z, rA.x), mul(az.x, rA.z)), sub(mul(bz.z, rB.x), mul(bz.x, rB.z)));

	let cxx = sub(mul(kyy, kzz), mul(kyz, kyz));
	let cyy = sub(mul(kxx, kzz), mul(kxz, kxz));
	let czz = sub(mul(kxx, kyy), mul(kxy, kxy));
	let cxy = sub(mul(kxz, kyz), mul(kxy, kzz));
	let cxz = sub(mul(kxy, kyz), mul(kyy, kxz));
	let cyz = sub(mul(kxy, kxz), mul(kxx, kyz));

	let det = dot3(kxx, cxx, kxy, cxy, kxz, cxz);
	let valid = f32x4.gt(f32x4.abs(det), f32x4.splat(1000.0 * FLT_MIN));
	let p = group + JG_INVERSE;
	v128.store(p, cxx);
	v128.store(p + 16, cyy);
	v128.store(p + 32, czz);
	v128.store(p + 48, cxy);
	v128.store(p + 64, cxz);
	v128.store(p + 80, cyz);
	v128.store(p + 96, v128.bitselect(f32x4.div(f32x4.splat(1.0), det), f32x4.splat(NaN), valid));
}

// After the scalar prepare of the group's joints
export function b3PrepareJointGroup<T>(group: usize, joints: Array<b3JointSim>, start: i32, context: b3StepContext): bool {
	for (let i = 0; i < 4; ++i) {
		let base = joints[start + i];
		if (base.type != b3_sphericalJoint || base.forceThreshold < FLT_MAX || base.torqueThreshold < FLT_MAX) {
			return false;
		}
		let sim = changetype<b3SphericalJointSim>(base);
		ref joint = sim.sphericalJoint;
		if (joint.enableSpring || joint.enableMotor || joint.enableConeLimit || joint.enableTwistLimit) {
			return false;
		}
	}

	for (let i = 0; i < 4; ++i) {
		let base = joints[start + i];
		let sim = changetype<b3SphericalJointSim>(base);
		ref joint = sim.sphericalJoint;
		let lane = group + 4 * <usize>i;

		store<usize>(lane + JG_JOINTS, changetype<usize>(base));
		store<usize>(lane + JG_STATESA, b3StateAddress(context.states, joint.indexA));
		store<usize>(lane + JG_STATESB, b3StateAddress(context.states, joint.indexB));
		store<f32>(lane + JG_INVMASSA, base.invMassA);
		store<f32>(lane + JG_INVMASSB, base.invMassB);
		storeLane(lane + JG_INVIA, base.invIA.cx);
		storeLane(lane + JG_INVIA + 48, base.invIA.cy);
		storeLane(lane + JG_INVIA + 96, base.invIA.cz);
		storeLane(lane + JG_INVIB, base.invIB.cx);
		storeLane(lane + JG_INVIB + 48, base.invIB.cy);
		storeLane(lane + JG_INVIB + 96, base.invIB.cz);
		storeLane(lane + JG_FRAMEA, joint.frameA.p);
		storeLane(lane + JG_FRAMEB, joint.frameB.p);
		storeLane(lane + JG_DELTACENTER, joint.deltaCenter);
		storeLane(lane + JG_ANGULARIMPULSE, b3SphericalAngularImpulse(joint));
		store<f32>(lane + JG_BIASRATE, base.constraintSoftness.biasRate);
		store<f32>(lane + JG_MASSSCALE, base.constraintSoftness.massScale);
		store<f32>(lane + JG_IMPULSESCALE, base.constraintSoftness.impulseScale);
		storeLane(lane + JG_LINEARIMPULSE, joint.linearImpulse);
	}

	updateGeometry<T>(group);
	return true;
}

export function b3WarmStartJointGroup<T>(group: usize): void {
	let impulse = loadVec<T>(group + JG_LINEARIMPULSE);
	let angular = loadVec<T>(group + JG_ANGULARIMPULSE);
	applyImpulse(
		group,
		gatherStates<T>(group + JG_STATESA, JS_V).v,
		gatherStates<T>(group + JG_STATESA, JS_W).v,
		gatherStates<T>(group + JG_STATESB, JS_V).v,
		gatherStates<T>(group + JG_STATESB, JS_W).v,
		impulse,
		addVec(cross(loadVec<T>(group + JG_RA), impulse), angular),
		addVec(cross(loadVec<T>(group + JG_RB), impulse), angular)
	);
}

@inline function applyImpulse<T>(
	group: usize,
	vA: Vec3V<T>,
	wA: Vec3V<T>,
	vB: Vec3V<T>,
	wB: Vec3V<T>,
	impulse: Vec3V<T>,
	angularA: Vec3V<T>,
	angularB: Vec3V<T>
): void {
	scatterStates(
		group + JG_STATESA,
		subVec(vA, scale(v128.load(group + JG_INVMASSA), impulse)),
		subVec(wA, mulMV(group + JG_INVIA, angularA))
	);
	scatterStates(
		group + JG_STATESB,
		addVec(vB, scale(v128.load(group + JG_INVMASSB), impulse)),
		addVec(wB, mulMV(group + JG_INVIB, angularB))
	);
}

export function b3SolveJointGroup<T>(group: usize, useBias: bool): void {
	// Without bias this is relax, the first pass after the positions moved
	if (!useBias) {
		updateGeometry<T>(group);
	}

	let vA = gatherStates<T>(group + JG_STATESA, JS_V).v;
	let wA = gatherStates<T>(group + JG_STATESA, JS_W).v;
	let vB = gatherStates<T>(group + JG_STATESB, JS_V).v;
	let wB = gatherStates<T>(group + JG_STATESB, JS_W).v;
	let rA = loadVec<T>(group + JG_RA);
	let rB = loadVec<T>(group + JG_RB);

	let cdot = subVec(subVec(addVec(vB, cross(wB, rB)), vA), cross(wA, rA));

	let zero = f32x4.splat(0.0);
	let bias = Vec3V<T>(zero, zero, zero);
	let massScale = f32x4.splat(1.0);
	let impulseScale = zero;
	if (useBias) {
		bias = scale(v128.load(group + JG_BIASRATE), loadVec<T>(group + JG_SEPARATION));
		massScale = v128.load(group + JG_MASSSCALE);
		impulseScale = v128.load(group + JG_IMPULSESCALE);
	}

	let rhs = addVec(cdot, bias);
	let p = group + JG_INVERSE;
	let cxy = v128.load(p + 48);
	let cxz = v128.load(p + 64);
	let cyz = v128.load(p + 80);
	let invDet = v128.load(p + 96);
	let valid = f32x4.eq(invDet, invDet);
	let b = Vec3V<T>(
		v128.and(mul(invDet, dot3(v128.load(p), rhs.x, cxy, rhs.y, cxz, rhs.z)), valid),
		v128.and(mul(invDet, dot3(cxy, rhs.x, v128.load(p + 16), rhs.y, cyz, rhs.z)), valid),
		v128.and(mul(invDet, dot3(cxz, rhs.x, cyz, rhs.y, v128.load(p + 32), rhs.z)), valid)
	);

	let old = loadVec<T>(group + JG_LINEARIMPULSE);
	let impulse = subVec(scale(f32x4.neg(massScale), b), scale(impulseScale, old));
	storeVec(group + JG_LINEARIMPULSE, addVec(old, impulse));

	applyImpulse(group, vA, wA, vB, wB, impulse, cross(rA, impulse), cross(rB, impulse));
}

export function b3StoreJointGroups(groups: StaticArray<b3JointGroup>, count: i32): void {
	for (let i = 0; i < count; ++i) {
		if (!groups[i].wide) {
			continue;
		}
		let impulses = changetype<usize>(groups) + <usize>i * sizeof<b3JointGroup>() + JG_LINEARIMPULSE;
		for (let lane = 0; lane < 4; ++lane) {
			let p = impulses + 4 * <usize>lane;
			let sim = changetype<b3SphericalJointSim>(groups[i].joints[lane]);
			sim.sphericalJoint.linearImpulse = b3Vec3(load<f32>(p), load<f32>(p + 16), load<f32>(p + 32));
		}
	}
}
