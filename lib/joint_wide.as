// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT
// Spherical and revolute joints four at a time, bit for bit the scalar kernels in lib/spherical_joint.as and
// lib/revolute_joint.as. T is v128, generic only so a build without SIMD never compiles it.

import { B3_NULL_INDEX, FLT_MAX, FLT_MIN } from "./core";
import { b3ArrayData, b3BodySim, b3BodyState, b3StateAddress, b3_dynamicFlag, b3_identityStates } from "./body";
import { b3JointSim, b3PrepareJoint, b3RevoluteJoint, b3RevoluteJointSim, b3SphericalJoint, b3SphericalJointSim } from "./joint";
import { b3MinFloat, b3Quat, b3Transform, b3Vec3 } from "./math_functions";
import { b3_awakeSet } from "./physics_world";
import { b3FloatW4, b3SetLoadL, b3TransposeL } from "./simd";
import { b3MakeSoft, b3Softness, b3StepContext } from "./solver";
import { b3ClearRevoluteImpulses } from "./revolute_joint";
import { b3ClearSphericalImpulses, b3SphericalAngularImpulse } from "./spherical_joint";
import { b3JointType, b3_revoluteJoint, b3_sphericalJoint } from "./types";
import {
	QuatV,
	Vec3V,
	add,
	addVec,
	cross,
	dot,
	dot3,
	dotQuat,
	invMulQuat,
	mul,
	mulAdd,
	mulQuat,
	mulSub,
	negVec,
	negateQuatIf,
	rotate,
	rotateVec,
	scale,
	select,
	selectVec,
	sub,
	subVec,
	swingAngle,
	twistAngle,
} from "./vec3_wide";

export const B3_JOINT_GROUP: i32 = 4;

// Which kernel solves a group
export const b3_scalarGroup: i32 = 0;
// Spherical joints with no spring, motor or limit
export const b3_pointGroup: i32 = 1;
export const b3_sphericalGroup: i32 = 2;
export const b3_revoluteGroup: i32 = 3;

// The wide group a joint type sorts into, b3_scalarGroup when it has none
@inline export function b3JointGroupKind(type: b3JointType): i32 {
	return type == b3_sphericalJoint ? b3_sphericalGroup : type == b3_revoluteJoint ? b3_revoluteGroup : b3_scalarGroup;
}

// The angular part of a spherical or revolute group, in the slots below
export struct b3JointAngularGroup {
	slots: FixedArray<b3FloatW4, 64>;
}

export struct b3JointGroup {
	kind: i32 = 0;
	count: i32 = 0;

	// The first count joint sims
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

// Lane masks, then the fields both types have. ENABLED is any angular part on a body that can turn, ANGLE the twist.
const JA_ENABLED: usize = 16 * 0;
const JA_SPRING: usize = 16 * 1;
const JA_MOTOR: usize = 16 * 2;
const JA_FRAMEAQ: usize = 16 * 3;
const JA_FRAMEBQ: usize = 16 * 7;
const JA_SPRINGBIASRATE: usize = 16 * 11;
const JA_SPRINGMASS: usize = 16 * 12;
const JA_SPRINGIMPULSE: usize = 16 * 13;
const JA_MAXMOTOR: usize = 16 * 14;
const JA_LOWERANGLE: usize = 16 * 15;
const JA_UPPERANGLE: usize = 16 * 16;
const JA_LOWERIMPULSE: usize = 16 * 17;
const JA_UPPERIMPULSE: usize = 16 * 18;
const JA_ANGLE: usize = 16 * 19;

// Spherical
const SP_TWIST: usize = 16 * 20;
const SP_CONE: usize = 16 * 21;
const SP_SPRINGSUM: usize = 16 * 22;
const SP_MOTORSUM: usize = 16 * 25;
const SP_SWINGSUM: usize = 16 * 28;
const SP_TARGET: usize = 16 * 29;
const SP_MOTORVELOCITY: usize = 16 * 33;
const SP_CONEANGLE: usize = 16 * 36;
const SP_SWINGAXIS: usize = 16 * 37;
const SP_TWISTJACOBIAN: usize = 16 * 40;
const SP_TWISTRESPONSE: usize = 16 * 43;
const SP_ROTATIONMASS: usize = 16 * 46;
const SP_SWINGMASS: usize = 16 * 55;
const SP_TWISTMASS: usize = 16 * 56;
const SP_SPRINGBIAS: usize = 16 * 57;
const SP_SWINGANGLE: usize = 16 * 60;

// Revolute. AXISX and AXISY are the axes the warm start uses.
const RV_LIMIT: usize = 16 * 20;
const RV_TURNS: usize = 16 * 21;
const RV_SPRINGSUM: usize = 16 * 22;
const RV_MOTORSUM: usize = 16 * 23;
const RV_PERPIMPULSE: usize = 16 * 24;
const RV_MOTORSPEED: usize = 16 * 26;
const RV_TARGETANGLE: usize = 16 * 27;
const RV_AXIALMASS: usize = 16 * 28;
const RV_AXIS: usize = 16 * 29;
const RV_AXISA: usize = 16 * 32;
const RV_AXISB: usize = 16 * 35;
const RV_AXIALK: usize = 16 * 38;
const RV_AXISX: usize = 16 * 39;
const RV_AXISY: usize = 16 * 42;
const RV_PERPX: usize = 16 * 45;
const RV_PERPY: usize = 16 * 48;
const RV_TILT: usize = 16 * 51;
const RV_PERPMASS: usize = 16 * 53;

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

// One row of the four states listed at p
@inline function gatherStates<T>(p: usize, offset: usize): QuatV<T> {
	let c = b3TransposeL<T>(
		v128.load(load<usize>(p) + offset),
		v128.load(load<usize>(p + 4) + offset),
		v128.load(load<usize>(p + 8) + offset),
		v128.load(load<usize>(p + 12) + offset)
	);
	return QuatV<T>(Vec3V<T>(c.c0, c.c1, c.c2), c.c3);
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

// b3AddMM( invIA, invIB ) times v
@inline function mulInertiaSum<T>(group: usize, v: Vec3V<T>): Vec3V<T> {
	let a = group + JG_INVIA;
	let b = group + JG_INVIB;
	return rotate(
		addVec(loadVec<T>(a), loadVec<T>(b)),
		addVec(loadVec<T>(a + 48), loadVec<T>(b + 48)),
		addVec(loadVec<T>(a + 96), loadVec<T>(b + 96)),
		v.x,
		v.y,
		v.z
	);
}

@inline function loadQuat<T>(p: usize): QuatV<T> {
	return QuatV<T>(loadVec<T>(p), v128.load(p + 48));
}

function updateSphericalGeometry<T>(angular: usize, dqA: QuatV<T>, dqB: QuatV<T>): void {
	let quatA = mulQuat(dqA, loadQuat<T>(angular + JA_FRAMEAQ));
	let relQ = invMulQuat(quatA, mulQuat(dqB, loadQuat<T>(angular + JA_FRAMEBQ)));

	if (v128.any_true(v128.load(angular + JA_SPRING))) {
		// b3DeltaQuatToRotation
		let target = loadQuat<T>(angular + SP_TARGET);
		let q = negateQuatIf(f32x4.lt(dotQuat(relQ, target), f32x4.splat(0.0)), relQ);
		let diff = QuatV<T>(subVec(target.v, q.v), sub(target.s, q.s));
		let turn = scale(f32x4.splat(2.0), mulQuat(diff, QuatV<T>(negVec(q.v), q.s)).v);
		storeVec(angular + SP_SPRINGBIAS, scale(v128.load(angular + JA_SPRINGBIASRATE), negVec(rotateVec(quatA, turn))));
	}
	v128.store(angular + JA_ANGLE, twistAngle(relQ));
	v128.store(angular + SP_SWINGANGLE, swingAngle(relQ));
}

// Half the axis of frame A turned by relQ, as b3PrepareRevoluteJoint has it
@inline function perpAxis<T>(quatA: QuatV<T>, relQ: QuatV<T>, axis: Vec3V<T>): Vec3V<T> {
	return scale(f32x4.splat(0.5), rotateVec(quatA, addVec(scale(relQ.s, axis), cross(relQ.v, axis))));
}

function updateRevoluteGeometry<T>(group: usize, angular: usize, dqA: QuatV<T>, dqB: QuatV<T>): void {
	let quatA = mulQuat(dqA, loadQuat<T>(angular + JA_FRAMEAQ));
	let quatB = mulQuat(dqB, loadQuat<T>(angular + JA_FRAMEBQ));
	let zero = f32x4.splat(0.0);
	let one = f32x4.splat(1.0);
	let relQ = invMulQuat(quatA, negateQuatIf(f32x4.lt(dotQuat(quatA, quatB), zero), quatB));

	v128.store(angular + JA_ANGLE, twistAngle(relQ));
	v128.store(angular + RV_TILT, relQ.v.x);
	v128.store(angular + RV_TILT + 16, relQ.v.y);

	let x = perpAxis(quatA, relQ, Vec3V<T>(one, zero, zero));
	let y = perpAxis(quatA, relQ, Vec3V<T>(zero, one, zero));
	storeVec(angular + RV_PERPX, x);
	storeVec(angular + RV_PERPY, y);

	// b3Solve2 up to its right hand side, NaN when it is singular
	let responseY = mulInertiaSum(group, y);
	let kxx = dot(x, mulInertiaSum(group, x));
	let kyy = dot(y, responseY);
	let kxy = dot(x, responseY);
	let det = sub(mul(kxx, kyy), mul(kxy, kxy));
	let valid = f32x4.gt(det, f32x4.splat(1000.0 * FLT_MIN));
	let invDet = select(valid, f32x4.div(one, det), f32x4.splat(NaN));
	v128.store(angular + RV_PERPMASS, mul(invDet, kyy));
	v128.store(angular + RV_PERPMASS + 16, mul(invDet, kxy));
	v128.store(angular + RV_PERPMASS + 32, mul(invDet, kxx));
}

// What depends on the positions
function updateGeometry<T>(kind: i32, group: usize, angular: usize): void {
	let dqA = gatherStates<T>(group + JG_STATESA, JS_DQ);
	let dqB = gatherStates<T>(group + JG_STATESB, JS_DQ);
	let rA = rotateVec(dqA, loadVec<T>(group + JG_FRAMEA));
	let rB = rotateVec(dqB, loadVec<T>(group + JG_FRAMEB));
	if (kind == b3_sphericalGroup) {
		updateSphericalGeometry(angular, dqA, dqB);
	} else if (kind == b3_revoluteGroup) {
		updateRevoluteGeometry(group, angular, dqA, dqB);
	}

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
	v128.store(p + 96, select(valid, f32x4.div(f32x4.splat(1.0), det), f32x4.splat(NaN)));
}

// An upper bound on the groups b3SortJointGroups makes: each of its three runs may end in a partial group
export function b3MaxJointGroupCount(jointCount: i32): i32 {
	return jointCount == 0 ? 0 : (jointCount + B3_JOINT_GROUP - 1) / B3_JOINT_GROUP + 2;
}

// Splits a color's joints into groups of one kind from groups[start]. A color's joints share no dynamic body, so
// their order is free. Returns the group count.
export function b3SortJointGroups(
	joints: Array<b3JointSim>,
	types: Array<b3JointType>,
	groups: StaticArray<b3JointGroup>,
	start: i32
): i32 {
	let next = start;
	// The open group of each kind
	let open: FixedArray<i32, 4>;
	for (let i = 0; i < 4; ++i) {
		open[i] = -1;
	}

	for (let i = 0; i < joints.length; ++i) {
		let kind = b3_scalarGroup;
		if (ASC_FEATURE_SIMD) {
			kind = b3JointGroupKind(types[i]);
		}
		if (open[kind] < 0) {
			open[kind] = next;
			groups[next].kind = kind;
			groups[next].count = 0;
			next += 1;
		}

		ref group = groups[open[kind]];
		group.joints[group.count] = changetype<usize>(joints[i]);
		group.count += 1;
		if (group.count == B3_JOINT_GROUP) {
			open[kind] = -1;
		}
	}
	return next - start;
}

@inline function storeMask(p: usize, on: bool): void {
	store<i32>(p, on ? -1 : 0);
}

// The kernel for a group whose joints are all of the type of kind
function groupKind(kind: i32, group: ref b3JointGroup): i32 {
	let plain = kind == b3_sphericalGroup;
	for (let i = 0; i < group.count; ++i) {
		let base = changetype<b3JointSim>(group.joints[i]);
		if (base.forceThreshold < FLT_MAX || base.torqueThreshold < FLT_MAX) {
			return b3_scalarGroup;
		}
		if (plain) {
			let sim = changetype<b3SphericalJointSim>(base);
			ref joint = sim.sphericalJoint;
			plain = !(joint.enableSpring || joint.enableMotor || joint.enableConeLimit || joint.enableTwistLimit);
		}
	}
	return plain ? b3_pointGroup : kind;
}

const BSIM_ROTATION = offsetof<b3BodySim>("transform") + offsetof<b3Transform>("q");
const BSIM_CENTER = offsetof<b3BodySim>("center");
const BSIM_LOCALCENTER = offsetof<b3BodySim>("localCenter");
const BSIM_INVMASS = offsetof<b3BodySim>("invMass");
const BSIM_INVINERTIA = offsetof<b3BodySim>("invInertiaWorld");

const SPHERICAL = offsetof<b3SphericalJointSim>("sphericalJoint");
const REVOLUTE = offsetof<b3RevoluteJointSim>("revoluteJoint");

// Stand in for the bodies and joints of empty lanes
const s_zeroSims = new StaticArray<b3BodySim>(1);
const s_zeroJoint = new StaticArray<u8>(<i32>(SPHERICAL + sizeof<b3SphericalJoint>() + REVOLUTE + sizeof<b3RevoluteJoint>()));

@inline function gatherRows<T>(p: ref FixedArray<usize, 4>, offset: usize): QuatV<T> {
	let c = b3TransposeL<T>(v128.load(p[0] + offset), v128.load(p[1] + offset), v128.load(p[2] + offset), v128.load(p[3] + offset));
	return QuatV<T>(Vec3V<T>(c.c0, c.c1, c.c2), c.c3);
}

@inline function storeQuat<T>(p: usize, q: QuatV<T>): void {
	storeVec(p, q.v);
	v128.store(p + 48, q.s);
}

// Loads a body's masses into the group and returns its rotated anchor
function prepareBody<T>(sims: ref FixedArray<usize, 4>, joints: ref FixedArray<usize, 4>, localFrame: usize, invMass: usize, invInertia: usize): Vec3V<T> {
	v128.store(invMass, b3SetLoadL<T>(sims[0] + BSIM_INVMASS, sims[1] + BSIM_INVMASS, sims[2] + BSIM_INVMASS, sims[3] + BSIM_INVMASS));
	for (let row: usize = 0; row < 2; ++row) {
		storeQuat(invInertia + 64 * row, gatherRows<T>(sims, BSIM_INVINERTIA + 16 * row));
	}
	let last = BSIM_INVINERTIA + 32;
	v128.store(invInertia + 128, b3SetLoadL<T>(sims[0] + last, sims[1] + last, sims[2] + last, sims[3] + last));

	let anchor = subVec(gatherRows<T>(joints, localFrame).v, gatherRows<T>(sims, BSIM_LOCALCENTER).v);
	return rotateVec(gatherRows<T>(sims, BSIM_ROTATION), anchor);
}

@inline function frameRotation<T>(sims: ref FixedArray<usize, 4>, joints: ref FixedArray<usize, 4>, localFrame: usize): QuatV<T> {
	return mulQuat(gatherRows<T>(sims, BSIM_ROTATION), gatherRows<T>(joints, localFrame + offsetof<b3Transform>("q")));
}

@inline function axisZ<T>(q: QuatV<T>): Vec3V<T> {
	let zero = f32x4.splat(0.0);
	return rotateVec(q, Vec3V<T>(zero, zero, f32x4.splat(1.0)));
}

// One over the inertia sum about an axis, zero when there is none
@inline function axisMass<T>(group: usize, axis: Vec3V<T>): T {
	let k = dot(axis, mulInertiaSum(group, axis));
	return v128.and(f32x4.gt(k, f32x4.splat(0.0)), f32x4.div(f32x4.splat(1.0), k));
}

@inline function normalize<T>(a: Vec3V<T>): Vec3V<T> {
	let lengthSquared = dot(a, a);
	let s = f32x4.div(f32x4.splat(1.0), f32x4.sqrt(lengthSquared));
	let valid = f32x4.gt(lengthSquared, f32x4.splat(1000.0 * FLT_MIN));
	return Vec3V<T>(v128.and(valid, mul(s, a.x)), v128.and(valid, mul(s, a.y)), v128.and(valid, mul(s, a.z)));
}

@inline function maskSlot<T>(p: usize, mask: T): void {
	v128.store(p, v128.and(v128.load(p), mask));
}

function prepareSphericalLane(lane: usize, joint: ref b3SphericalJoint, context: b3StepContext): void {
	storeMask(
		lane + JA_ENABLED,
		joint.enableSpring || joint.enableMotor || joint.enableTwistLimit || joint.enableConeLimit
	);
	storeMask(lane + JA_SPRING, joint.enableSpring);
	storeMask(lane + JA_MOTOR, joint.enableMotor);
	storeMask(lane + SP_TWIST, joint.enableTwistLimit);
	storeMask(lane + SP_CONE, joint.enableConeLimit);
	let softness = b3MakeSoft(joint.hertz, joint.dampingRatio, context.h);
	store<f32>(lane + JA_SPRINGBIASRATE, softness.biasRate);
	store<f32>(lane + JA_SPRINGMASS, softness.massScale);
	store<f32>(lane + JA_SPRINGIMPULSE, softness.impulseScale);
	store<f32>(lane + JA_MAXMOTOR, joint.maxMotorTorque * context.h);
}

function prepareRevoluteLane(lane: usize, joint: ref b3RevoluteJoint, context: b3StepContext): void {
	storeMask(lane + JA_ENABLED, joint.enableSpring || joint.enableMotor || joint.enableLimit);
	storeMask(lane + JA_SPRING, joint.enableSpring);
	storeMask(lane + JA_MOTOR, joint.enableMotor);
	storeMask(lane + RV_LIMIT, joint.enableLimit);
	let softness = b3MakeSoft(joint.hertz, joint.dampingRatio, context.h);
	store<f32>(lane + JA_SPRINGBIASRATE, softness.biasRate);
	store<f32>(lane + JA_SPRINGMASS, softness.massScale);
	store<f32>(lane + JA_SPRINGIMPULSE, softness.impulseScale);
	store<f32>(lane + JA_MAXMOTOR, joint.maxMotorTorque * context.h);
}

// The rest of b3PrepareSphericalJoint, once the frames and enabled parts are in the slots
function prepareSphericalAngular<T>(joints: ref FixedArray<usize, 4>, group: usize, angular: usize): void {
	storeVec(angular + SP_SPRINGSUM, gatherRows<T>(joints, SPHERICAL + offsetof<b3SphericalJoint>("springImpulse")).v);
	storeVec(angular + SP_MOTORSUM, gatherRows<T>(joints, SPHERICAL + offsetof<b3SphericalJoint>("motorImpulse")).v);
	storeVec(angular + SP_MOTORVELOCITY, gatherRows<T>(joints, SPHERICAL + offsetof<b3SphericalJoint>("motorVelocity")).v);
	storeQuat(angular + SP_TARGET, gatherRows<T>(joints, SPHERICAL + offsetof<b3SphericalJoint>("targetRotation")));
	// The lower, upper and swing fields are neighbors
	let impulses = gatherRows<T>(joints, SPHERICAL + offsetof<b3SphericalJoint>("lowerTwistImpulse")).v;
	v128.store(angular + JA_LOWERIMPULSE, impulses.x);
	v128.store(angular + JA_UPPERIMPULSE, impulses.y);
	v128.store(angular + SP_SWINGSUM, impulses.z);
	let angles = gatherRows<T>(joints, SPHERICAL + offsetof<b3SphericalJoint>("lowerTwistAngle")).v;
	v128.store(angular + JA_LOWERANGLE, angles.x);
	v128.store(angular + JA_UPPERANGLE, angles.y);
	v128.store(angular + SP_CONEANGLE, angles.z);

	let quatA = loadQuat<T>(angular + JA_FRAMEAQ);
	let quatB = loadQuat<T>(angular + JA_FRAMEBQ);
	let coneAxis = axisZ(quatA);
	let swingAxis = normalize(cross(coneAxis, axisZ(quatB)));
	v128.store(angular + SP_SWINGMASS, axisMass(group, swingAxis));

	let relQ = invMulQuat(quatA, quatB);
	let tanThetaOver2 = f32x4.sqrt(f32x4.div(
		add(mul(relQ.v.x, relQ.v.x), mul(relQ.v.y, relQ.v.y)),
		add(mul(relQ.v.z, relQ.v.z), mul(relQ.s, relQ.s))
	));
	let twistJacobian = mulAdd(coneAxis, tanThetaOver2, cross(swingAxis, coneAxis));
	v128.store(angular + SP_TWISTMASS, axisMass(group, twistJacobian));

	// A joint without the limit keeps its last axis, which the warm start reads
	let oldSwing = gatherRows<T>(joints, SPHERICAL + offsetof<b3SphericalJoint>("swingAxis")).v;
	let oldTwist = gatherRows<T>(joints, SPHERICAL + offsetof<b3SphericalJoint>("twistJacobian")).v;
	twistJacobian = selectVec(v128.load(angular + SP_TWIST), twistJacobian, oldTwist);
	storeVec(angular + SP_SWINGAXIS, selectVec(v128.load(angular + SP_CONE), swingAxis, oldSwing));
	storeVec(angular + SP_TWISTJACOBIAN, twistJacobian);
	storeVec(angular + SP_TWISTRESPONSE, mulInertiaSum(group, twistJacobian));

	// b3InvertMatrix
	let cX = addVec(loadVec<T>(group + JG_INVIA), loadVec<T>(group + JG_INVIB));
	let cY = addVec(loadVec<T>(group + JG_INVIA + 48), loadVec<T>(group + JG_INVIB + 48));
	let cZ = addVec(loadVec<T>(group + JG_INVIA + 96), loadVec<T>(group + JG_INVIB + 96));
	let rX = cross(cY, cZ);
	let det = dot(cX, rX);
	let invDet = v128.and(f32x4.gt(det, f32x4.splat(1000.0 * FLT_MIN)), f32x4.div(f32x4.splat(1.0), det));
	rX = scale(invDet, rX);
	let rY = scale(invDet, cross(cZ, cX));
	let rZ = scale(invDet, cross(cX, cY));
	storeVec(angular + SP_ROTATIONMASS, Vec3V<T>(rX.x, rY.x, rZ.x));
	storeVec(angular + SP_ROTATIONMASS + 48, Vec3V<T>(rX.y, rY.y, rZ.y));
	storeVec(angular + SP_ROTATIONMASS + 96, Vec3V<T>(rX.z, rY.z, rZ.z));
}

// The rest of b3PrepareRevoluteJoint, once the frames and enabled parts are in the slots
function prepareRevoluteAngular<T>(joints: ref FixedArray<usize, 4>, group: usize, angular: usize): void {
	// Both sets of four fields are neighbors
	let impulses = gatherRows<T>(joints, REVOLUTE + offsetof<b3RevoluteJoint>("springImpulse"));
	v128.store(angular + RV_SPRINGSUM, impulses.v.x);
	v128.store(angular + RV_MOTORSUM, impulses.v.y);
	v128.store(angular + JA_LOWERIMPULSE, impulses.v.z);
	v128.store(angular + JA_UPPERIMPULSE, impulses.s);
	let targets = gatherRows<T>(joints, REVOLUTE + offsetof<b3RevoluteJoint>("motorSpeed"));
	v128.store(angular + RV_MOTORSPEED, targets.v.x);
	v128.store(angular + RV_TARGETANGLE, targets.v.y);
	v128.store(angular + JA_LOWERANGLE, targets.v.z);
	v128.store(angular + JA_UPPERANGLE, targets.s);
	let perpImpulse = gatherRows<T>(joints, REVOLUTE + offsetof<b3RevoluteJoint>("perpImpulse")).v;
	v128.store(angular + RV_PERPIMPULSE, perpImpulse.x);
	v128.store(angular + RV_PERPIMPULSE + 16, perpImpulse.y);

	let quatA = loadQuat<T>(angular + JA_FRAMEAQ);
	let axis = axisZ(quatA);
	storeVec(angular + RV_AXIS, axis);
	v128.store(angular + RV_AXIALMASS, axisMass(group, axis));

	let relQ = invMulQuat(quatA, loadQuat<T>(angular + JA_FRAMEBQ));
	let zero = f32x4.splat(0.0);
	let one = f32x4.splat(1.0);
	storeVec(angular + RV_AXISX, perpAxis(quatA, relQ, Vec3V<T>(one, zero, zero)));
	storeVec(angular + RV_AXISY, perpAxis(quatA, relQ, Vec3V<T>(zero, one, zero)));

	let gA = mulMV(group + JG_INVIA, axis);
	let gB = mulMV(group + JG_INVIB, axis);
	storeVec(angular + RV_AXISA, gA);
	storeVec(angular + RV_AXISB, gB);
	v128.store(angular + RV_AXIALK, dot(axis, addVec(gA, gB)));
}

// Only joints that can turn have enabled parts
function maskFixedRotation<T>(kind: i32, group: usize, angular: usize): void {
	let cY = addVec(loadVec<T>(group + JG_INVIA + 48), loadVec<T>(group + JG_INVIB + 48));
	let cZ = addVec(loadVec<T>(group + JG_INVIA + 96), loadVec<T>(group + JG_INVIB + 96));
	let det = dot(addVec(loadVec<T>(group + JG_INVIA), loadVec<T>(group + JG_INVIB)), cross(cY, cZ));
	let turns = v128.not(f32x4.lt(det, f32x4.splat(1000.0 * FLT_MIN)));
	maskSlot(angular + JA_ENABLED, turns);
	maskSlot(angular + JA_SPRING, turns);
	maskSlot(angular + JA_MOTOR, turns);
	if (kind == b3_sphericalGroup) {
		maskSlot(angular + SP_TWIST, turns);
		maskSlot(angular + SP_CONE, turns);
	} else {
		maskSlot(angular + RV_LIMIT, turns);
		v128.store(angular + RV_TURNS, turns);
	}
}

// b3PrepareJoint for four joints, straight from their bodies. What it would store in the joints goes in the group
// alone, and b3StoreJointGroups writes back what is read outside the solver.
export function b3PrepareJointGroup<T>(record: ref b3JointGroup, group: usize, angular: usize, context: b3StepContext): void {
	let kind = groupKind(record.kind, record);
	record.kind = kind;
	let count = record.count;
	if (kind == b3_scalarGroup) {
		for (let i = 0; i < count; ++i) {
			b3PrepareJoint(changetype<b3JointSim>(record.joints[i]), context);
		}
		return;
	}

	let world = context.world;
	let simsA: FixedArray<usize, 4>;
	let simsB: FixedArray<usize, 4>;
	let joints: FixedArray<usize, 4>;
	let hertz: f32 = -1.0;
	let dampingRatio: f32 = 0.0;
	let softness = b3Softness();

	if (count < B3_JOINT_GROUP) {
		// Lanes with no joint have no mass, no enabled part, and states nothing writes
		memory.fill(group + JG_INVMASSA, 0, sizeof<b3JointGroup>() - JG_INVMASSA);
		memory.fill(angular, 0, sizeof<b3JointAngularGroup>());
	}

	for (let i = 0; i < B3_JOINT_GROUP; ++i) {
		let lane = group + 4 * <usize>i;
		if (i >= count) {
			simsA[i] = changetype<usize>(s_zeroSims);
			simsB[i] = changetype<usize>(s_zeroSims);
			joints[i] = changetype<usize>(s_zeroJoint);
			record.statesA[i] = changetype<usize>(b3_identityStates);
			record.statesB[i] = changetype<usize>(b3_identityStates);
			continue;
		}

		joints[i] = record.joints[i];
		let base = changetype<b3JointSim>(record.joints[i]);
		let bodyA = world.bodies[base.bodyIdA];
		let bodyB = world.bodies[base.bodyIdB];
		simsA[i] = b3ArrayData(world.solverSets[bodyA.setIndex].bodySims) + <usize>bodyA.localIndex * sizeof<b3BodySim>();
		simsB[i] = b3ArrayData(world.solverSets[bodyB.setIndex].bodySims) + <usize>bodyB.localIndex * sizeof<b3BodySim>();
		record.statesA[i] = b3StateAddress(context.states, bodyA.setIndex == b3_awakeSet ? bodyA.localIndex : B3_NULL_INDEX);
		record.statesB[i] = b3StateAddress(context.states, bodyB.setIndex == b3_awakeSet ? bodyB.localIndex : B3_NULL_INDEX);

		if (base.constraintHertz != hertz || base.constraintDampingRatio != dampingRatio) {
			hertz = base.constraintHertz;
			dampingRatio = base.constraintDampingRatio;
			softness = b3MakeSoft(b3MinFloat(hertz, 0.25 * context.inv_h), dampingRatio, context.h);
		}
		store<f32>(lane + JG_BIASRATE, softness.biasRate);
		store<f32>(lane + JG_MASSSCALE, softness.massScale);
		store<f32>(lane + JG_IMPULSESCALE, softness.impulseScale);

		if (kind == b3_revoluteGroup) {
			let sim = changetype<b3RevoluteJointSim>(base);
			ref joint = sim.revoluteJoint;
			if (context.enableWarmStarting == false) {
				b3ClearRevoluteImpulses(joint);
			}
			prepareRevoluteLane(angular + 4 * <usize>i, joint, context);
		} else {
			let sim = changetype<b3SphericalJointSim>(base);
			ref joint = sim.sphericalJoint;
			if (context.enableWarmStarting == false) {
				b3ClearSphericalImpulses(joint);
			}
			if (kind == b3_pointGroup) {
				storeLane(lane + JG_ANGULARIMPULSE, b3SphericalAngularImpulse(joint));
			} else {
				prepareSphericalLane(angular + 4 * <usize>i, joint, context);
			}
		}
	}

	let localFrameA = offsetof<b3JointSim>("localFrameA");
	let localFrameB = offsetof<b3JointSim>("localFrameB");
	storeVec(group + JG_FRAMEA, prepareBody<T>(simsA, joints, localFrameA, group + JG_INVMASSA, group + JG_INVIA));
	storeVec(group + JG_FRAMEB, prepareBody<T>(simsB, joints, localFrameB, group + JG_INVMASSB, group + JG_INVIB));
	storeVec(group + JG_DELTACENTER, subVec(gatherRows<T>(simsB, BSIM_CENTER).v, gatherRows<T>(simsA, BSIM_CENTER).v));
	let linearImpulse = kind == b3_revoluteGroup
		? REVOLUTE + offsetof<b3RevoluteJoint>("linearImpulse")
		: SPHERICAL + offsetof<b3SphericalJoint>("linearImpulse");
	storeVec(group + JG_LINEARIMPULSE, gatherRows<T>(joints, linearImpulse).v);

	if (kind != b3_pointGroup) {
		storeQuat(angular + JA_FRAMEAQ, frameRotation<T>(simsA, joints, localFrameA));
		storeQuat(angular + JA_FRAMEBQ, frameRotation<T>(simsB, joints, localFrameB));
		if (kind == b3_sphericalGroup) {
			prepareSphericalAngular<T>(joints, group, angular);
		} else {
			prepareRevoluteAngular<T>(joints, group, angular);
		}
		maskFixedRotation<T>(kind, group, angular);
	}

	updateGeometry<T>(kind, group, angular);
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
		mulSub(vA, v128.load(group + JG_INVMASSA), impulse),
		subVec(wA, mulMV(group + JG_INVIA, angularA))
	);
	scatterStates(
		group + JG_STATESB,
		mulAdd(vB, v128.load(group + JG_INVMASSB), impulse),
		addVec(wB, mulMV(group + JG_INVIB, angularB))
	);
}

export function b3WarmStartJointGroup<T>(kind: i32, group: usize, angular: usize): void {
	let turn: Vec3V<T>;
	if (kind == b3_pointGroup) {
		turn = loadVec<T>(group + JG_ANGULARIMPULSE);
	} else {
		let lower = v128.load(angular + JA_LOWERIMPULSE);
		let upper = v128.load(angular + JA_UPPERIMPULSE);
		if (kind == b3_sphericalGroup) {
			turn = addVec(loadVec<T>(angular + SP_SPRINGSUM), loadVec<T>(angular + SP_MOTORSUM));
			turn = mulSub(turn, v128.load(angular + SP_SWINGSUM), loadVec<T>(angular + SP_SWINGAXIS));
			turn = mulAdd(turn, sub(lower, upper), loadVec<T>(angular + SP_TWISTJACOBIAN));
		} else {
			let axial = sub(add(add(v128.load(angular + RV_SPRINGSUM), v128.load(angular + RV_MOTORSUM)), lower), upper);
			turn = addVec(
				scale(v128.load(angular + RV_PERPIMPULSE), loadVec<T>(angular + RV_AXISX)),
				scale(v128.load(angular + RV_PERPIMPULSE + 16), loadVec<T>(angular + RV_AXISY))
			);
			turn = mulAdd(turn, axial, loadVec<T>(angular + RV_AXIS));
		}
	}

	let impulse = loadVec<T>(group + JG_LINEARIMPULSE);
	applyImpulse(
		group,
		gatherStates<T>(group + JG_STATESA, JS_V).v,
		gatherStates<T>(group + JG_STATESA, JS_W).v,
		gatherStates<T>(group + JG_STATESB, JS_V).v,
		gatherStates<T>(group + JG_STATESB, JS_W).v,
		impulse,
		addVec(cross(loadVec<T>(group + JG_RA), impulse), turn),
		addVec(cross(loadVec<T>(group + JG_RB), impulse), turn)
	);
}

// The impulse change of one limit at distance c, and the new sum at p where the mask is on
@inline function solveLimit<T>(group: usize, p: usize, mask: T, c: T, mass: T, cdot: T, invH: T, useBias: bool): T {
	let zero = f32x4.splat(0.0);
	let one = f32x4.splat(1.0);
	let apart = f32x4.gt(c, zero);
	let bias = v128.and(mul(c, invH), apart);
	let massScale = one;
	let impulseScale = zero;
	if (useBias) {
		bias = select(apart, mul(c, invH), mul(v128.load(group + JG_BIASRATE), c));
		massScale = select(apart, one, v128.load(group + JG_MASSSCALE));
		impulseScale = select(apart, zero, v128.load(group + JG_IMPULSESCALE));
	}

	let old = v128.load(p);
	let lowest = f32x4.neg(old);
	let delta = sub(mul(mul(f32x4.neg(massScale), mass), add(cdot, bias)), mul(impulseScale, old));
	delta = select(f32x4.gt(delta, lowest), delta, lowest);
	v128.store(p, select(mask, add(old, delta), old));
	return delta;
}

struct TurnV<T> {
	wA: Vec3V<T>;
	wB: Vec3V<T>;
	constructor(wA: Vec3V<T>, wB: Vec3V<T>) {
		this.wA = wA;
		this.wB = wB;
	}
}

function solveSphericalAngular<T>(group: usize, angular: usize, w: TurnV<T>, invH: T, useBias: bool): TurnV<T> {
	let zero = f32x4.splat(0.0);
	let cdot = subVec(w.wB, w.wA);
	let total = Vec3V<T>(zero, zero, zero);

	let spring = v128.load(angular + JA_SPRING);
	if (v128.any_true(spring)) {
		let old = loadVec<T>(angular + SP_SPRINGSUM);
		let push = mulMV(angular + SP_ROTATIONMASS, addVec(cdot, loadVec<T>(angular + SP_SPRINGBIAS)));
		let impulse = mulSub(
			scale(f32x4.neg(v128.load(angular + JA_SPRINGMASS)), push),
			v128.load(angular + JA_SPRINGIMPULSE),
			old
		);
		storeVec(angular + SP_SPRINGSUM, selectVec(spring, addVec(old, impulse), old));
		cdot = selectVec(spring, addVec(cdot, mulInertiaSum(group, impulse)), cdot);
		total = selectVec(spring, addVec(total, impulse), total);
	}

	let motor = v128.load(angular + JA_MOTOR);
	if (v128.any_true(motor)) {
		let old = loadVec<T>(angular + SP_MOTORSUM);
		let push = mulMV(angular + SP_ROTATIONMASS, subVec(cdot, loadVec<T>(angular + SP_MOTORVELOCITY)));
		let sum = addVec(old, negVec(push));
		let length = f32x4.sqrt(dot(sum, sum));
		let most = v128.load(angular + JA_MAXMOTOR);
		sum = selectVec(f32x4.gt(length, most), scale(f32x4.div(most, length), sum), sum);
		let impulse = subVec(sum, old);
		storeVec(angular + SP_MOTORSUM, selectVec(motor, sum, old));
		cdot = selectVec(motor, addVec(cdot, mulInertiaSum(group, impulse)), cdot);
		total = selectVec(motor, addVec(total, impulse), total);
	}

	let twist = v128.load(angular + SP_TWIST);
	if (v128.any_true(twist)) {
		let jacobian = loadVec<T>(angular + SP_TWISTJACOBIAN);
		let response = loadVec<T>(angular + SP_TWISTRESPONSE);
		let mass = v128.load(angular + SP_TWISTMASS);
		let angle = v128.load(angular + JA_ANGLE);

		let c = sub(angle, v128.load(angular + JA_LOWERANGLE));
		let delta = solveLimit(group, angular + JA_LOWERIMPULSE, twist, c, mass, dot(cdot, jacobian), invH, useBias);
		cdot = selectVec(twist, mulAdd(cdot, delta, response), cdot);
		total = selectVec(twist, mulAdd(total, delta, jacobian), total);

		c = sub(v128.load(angular + JA_UPPERANGLE), angle);
		let away = f32x4.neg(dot(cdot, jacobian));
		delta = solveLimit(group, angular + JA_UPPERIMPULSE, twist, c, mass, away, invH, useBias);
		cdot = selectVec(twist, mulSub(cdot, delta, response), cdot);
		total = selectVec(twist, mulSub(total, delta, jacobian), total);
	}

	let cone = v128.load(angular + SP_CONE);
	if (v128.any_true(cone)) {
		let axis = loadVec<T>(angular + SP_SWINGAXIS);
		let c = sub(v128.load(angular + SP_CONEANGLE), v128.load(angular + SP_SWINGANGLE));
		let mass = v128.load(angular + SP_SWINGMASS);
		let away = f32x4.neg(dot(cdot, axis));
		let delta = solveLimit(group, angular + SP_SWINGSUM, cone, c, mass, away, invH, useBias);
		total = selectVec(cone, mulSub(total, delta, axis), total);
	}

	let enabled = v128.load(angular + JA_ENABLED);
	return TurnV<T>(
		selectVec(enabled, subVec(w.wA, mulMV(group + JG_INVIA, total)), w.wA),
		selectVec(enabled, addVec(w.wB, mulMV(group + JG_INVIB, total)), w.wB)
	);
}

function solveRevoluteAngular<T>(group: usize, angular: usize, w: TurnV<T>, invH: T, useBias: bool): TurnV<T> {
	let zero = f32x4.splat(0.0);
	let wA = w.wA;
	let wB = w.wB;

	let enabled = v128.load(angular + JA_ENABLED);
	if (v128.any_true(enabled)) {
		let k = v128.load(angular + RV_AXIALK);
		let mass = v128.load(angular + RV_AXIALMASS);
		let angle = v128.load(angular + JA_ANGLE);
		let cdot = dot(subVec(wB, wA), loadVec<T>(angular + RV_AXIS));
		let total = zero;

		let spring = v128.load(angular + JA_SPRING);
		if (v128.any_true(spring)) {
			let old = v128.load(angular + RV_SPRINGSUM);
			let bias = mul(v128.load(angular + JA_SPRINGBIASRATE), sub(angle, v128.load(angular + RV_TARGETANGLE)));
			let push = mul(mul(f32x4.neg(v128.load(angular + JA_SPRINGMASS)), mass), add(cdot, bias));
			let delta = sub(push, mul(v128.load(angular + JA_SPRINGIMPULSE), old));
			v128.store(angular + RV_SPRINGSUM, select(spring, add(old, delta), old));
			cdot = select(spring, add(cdot, mul(k, delta)), cdot);
			total = select(spring, add(total, delta), total);
		}

		let motor = v128.load(angular + JA_MOTOR);
		if (v128.any_true(motor)) {
			let old = v128.load(angular + RV_MOTORSUM);
			let most = v128.load(angular + JA_MAXMOTOR);
			let lower = sub(f32x4.neg(most), old);
			let upper = sub(most, old);
			let delta = mul(f32x4.neg(mass), sub(cdot, v128.load(angular + RV_MOTORSPEED)));
			delta = select(f32x4.lt(delta, lower), lower, select(f32x4.lt(upper, delta), upper, delta));
			v128.store(angular + RV_MOTORSUM, select(motor, add(old, delta), old));
			cdot = select(motor, add(cdot, mul(k, delta)), cdot);
			total = select(motor, add(total, delta), total);
		}

		let limit = v128.load(angular + RV_LIMIT);
		if (v128.any_true(limit)) {
			let c = sub(angle, v128.load(angular + JA_LOWERANGLE));
			let delta = solveLimit(group, angular + JA_LOWERIMPULSE, limit, c, mass, cdot, invH, useBias);
			cdot = select(limit, add(cdot, mul(k, delta)), cdot);
			total = select(limit, add(total, delta), total);

			c = sub(v128.load(angular + JA_UPPERANGLE), angle);
			delta = solveLimit(group, angular + JA_UPPERIMPULSE, limit, c, mass, f32x4.neg(cdot), invH, useBias);
			total = select(limit, sub(total, delta), total);
		}

		wA = selectVec(enabled, mulSub(wA, total, loadVec<T>(angular + RV_AXISA)), wA);
		wB = selectVec(enabled, mulAdd(wB, total, loadVec<T>(angular + RV_AXISB)), wB);
	}

	// Collinearity
	let biasX = zero;
	let biasY = zero;
	let massScale = f32x4.splat(1.0);
	let impulseScale = zero;
	if (useBias) {
		let rate = v128.load(group + JG_BIASRATE);
		biasX = mul(rate, v128.load(angular + RV_TILT));
		biasY = mul(rate, v128.load(angular + RV_TILT + 16));
		massScale = v128.load(group + JG_MASSSCALE);
		impulseScale = v128.load(group + JG_IMPULSESCALE);
	}

	let axisX = loadVec<T>(angular + RV_PERPX);
	let axisY = loadVec<T>(angular + RV_PERPY);
	let wRel = subVec(wB, wA);
	let x = add(dot(wRel, axisX), biasX);
	let y = add(dot(wRel, axisY), biasY);
	let mYY = v128.load(angular + RV_PERPMASS);
	let mXY = v128.load(angular + RV_PERPMASS + 16);
	let mXX = v128.load(angular + RV_PERPMASS + 32);
	let valid = f32x4.eq(mYY, mYY);
	let solX = v128.and(sub(mul(mYY, x), mul(mXY, y)), valid);
	let solY = v128.and(add(mul(f32x4.neg(mXY), x), mul(mXX, y)), valid);

	let turns = v128.load(angular + RV_TURNS);
	let oldX = v128.load(angular + RV_PERPIMPULSE);
	let oldY = v128.load(angular + RV_PERPIMPULSE + 16);
	let push = f32x4.neg(massScale);
	let deltaX = sub(mul(push, solX), mul(impulseScale, oldX));
	let deltaY = sub(mul(push, solY), mul(impulseScale, oldY));
	v128.store(angular + RV_PERPIMPULSE, select(turns, add(oldX, deltaX), oldX));
	v128.store(angular + RV_PERPIMPULSE + 16, select(turns, add(oldY, deltaY), oldY));

	storeVec(angular + RV_AXISX, selectVec(turns, axisX, loadVec<T>(angular + RV_AXISX)));
	storeVec(angular + RV_AXISY, selectVec(turns, axisY, loadVec<T>(angular + RV_AXISY)));

	let turn = addVec(scale(deltaX, axisX), scale(deltaY, axisY));
	return TurnV<T>(
		selectVec(turns, subVec(wA, mulMV(group + JG_INVIA, turn)), wA),
		selectVec(turns, addVec(wB, mulMV(group + JG_INVIB, turn)), wB)
	);
}

export function b3SolveJointGroup<T>(kind: i32, group: usize, angular: usize, invH: f32, useBias: bool): void {
	// Without bias this is relax, the first pass after the positions moved
	if (!useBias) {
		updateGeometry<T>(kind, group, angular);
	}

	let vA = gatherStates<T>(group + JG_STATESA, JS_V).v;
	let wA = gatherStates<T>(group + JG_STATESA, JS_W).v;
	let vB = gatherStates<T>(group + JG_STATESB, JS_V).v;
	let wB = gatherStates<T>(group + JG_STATESB, JS_W).v;

	if (kind == b3_sphericalGroup) {
		let w = solveSphericalAngular(group, angular, TurnV<T>(wA, wB), f32x4.splat(invH), useBias);
		wA = w.wA;
		wB = w.wB;
	} else if (kind == b3_revoluteGroup) {
		let w = solveRevoluteAngular(group, angular, TurnV<T>(wA, wB), f32x4.splat(invH), useBias);
		wA = w.wA;
		wB = w.wB;
	}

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

@inline function loadLane(p: usize): b3Vec3 {
	return b3Vec3(load<f32>(p), load<f32>(p + 16), load<f32>(p + 32));
}

@inline function loadLaneQuat(p: usize): b3Quat {
	return b3Quat(loadLane(p), load<f32>(p + 48));
}

export function b3StoreJointGroups(
	groups: StaticArray<b3JointGroup>,
	angularGroups: StaticArray<b3JointAngularGroup>,
	groupCount: i32
): void {
	for (let i = 0; i < groupCount; ++i) {
		let kind = groups[i].kind;
		if (kind == b3_scalarGroup) {
			continue;
		}

		let group = changetype<usize>(groups) + <usize>i * sizeof<b3JointGroup>();
		let angular = changetype<usize>(angularGroups) + <usize>i * sizeof<b3JointAngularGroup>();
		let count = groups[i].count;
		for (let j = 0; j < count; ++j) {
			let impulse = loadLane(group + JG_LINEARIMPULSE + 4 * <usize>j);
			let lane = angular + 4 * <usize>j;

			if (kind == b3_revoluteGroup) {
				let sim = changetype<b3RevoluteJointSim>(groups[i].joints[j]);
				ref joint = sim.revoluteJoint;
				joint.linearImpulse = impulse;
				joint.perpImpulse.x = load<f32>(lane + RV_PERPIMPULSE);
				joint.perpImpulse.y = load<f32>(lane + RV_PERPIMPULSE + 16);
				joint.springImpulse = load<f32>(lane + RV_SPRINGSUM);
				joint.motorImpulse = load<f32>(lane + RV_MOTORSUM);
				joint.lowerImpulse = load<f32>(lane + JA_LOWERIMPULSE);
				joint.upperImpulse = load<f32>(lane + JA_UPPERIMPULSE);
				joint.perpAxisX = loadLane(lane + RV_AXISX);
				joint.perpAxisY = loadLane(lane + RV_AXISY);
				// For b3GetRevoluteJointTorque
				joint.rotationAxisZ = loadLane(lane + RV_AXIS);
				joint.frameA.q = loadLaneQuat(lane + JA_FRAMEAQ);
				joint.frameB.q = loadLaneQuat(lane + JA_FRAMEBQ);
				continue;
			}

			let sim = changetype<b3SphericalJointSim>(groups[i].joints[j]);
			ref joint = sim.sphericalJoint;
			joint.linearImpulse = impulse;
			if (kind == b3_sphericalGroup) {
				joint.springImpulse = loadLane(lane + SP_SPRINGSUM);
				joint.motorImpulse = loadLane(lane + SP_MOTORSUM);
				joint.swingImpulse = load<f32>(lane + SP_SWINGSUM);
				joint.swingAxis = loadLane(lane + SP_SWINGAXIS);
				joint.twistJacobian = loadLane(lane + SP_TWISTJACOBIAN);
				joint.lowerTwistImpulse = load<f32>(lane + JA_LOWERIMPULSE);
				joint.upperTwistImpulse = load<f32>(lane + JA_UPPERIMPULSE);
			}
		}
	}
}
