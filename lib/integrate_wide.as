// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT
// The body integration of src/solver.c four bodies at a time, bit for bit the scalar loops in lib/solver.as.
// T is v128, generic only so a build without SIMD never compiles them.

import { FLT_MIN } from "./core";
import { B3_GYROSCOPIC_ITERATIONS } from "./constants";
import { b3BodySim, b3BodyState, b3_allLocks, b3_enableGyroscopicTorque } from "./body";
import { b3Transform, b3Vec3 } from "./math_functions";
import { b3ColumnsL, b3TransposeL } from "./simd";

const FS_W = offsetof<b3BodyState>("angularVelocity");
const FS_DP = offsetof<b3BodyState>("deltaPosition");
const FS_DQ = offsetof<b3BodyState>("deltaRotation");
const FSIM_Q = offsetof<b3BodySim>("transform") + offsetof<b3Transform>("q");
// flags is the lane after center
const FSIM_CENTER = offsetof<b3BodySim>("center");
const FSIM_FORCE = offsetof<b3BodySim>("force");
const FSIM_TORQUE = offsetof<b3BodySim>("torque");
const FSIM_INERTIA = offsetof<b3BodySim>("inertia");
const FSIM_INVINERTIAWORLD = offsetof<b3BodySim>("invInertiaWorld");

const STATE = sizeof<b3BodyState>();
const SIM = sizeof<b3BodySim>();

struct Vec3V<T> {
	x: T;
	y: T;
	z: T;
	constructor(x: T, y: T, z: T) {
		this.x = x;
		this.y = y;
		this.z = z;
	}
}

// The 16 bytes at p in each of four records, stride apart, as columns
@inline function gather<T>(p: usize, stride: usize): b3ColumnsL<T> {
	return b3TransposeL<T>(v128.load(p), v128.load(p + stride), v128.load(p + 2 * stride), v128.load(p + 3 * stride));
}

@inline function scatter<T>(p: usize, stride: usize, c0: T, c1: T, c2: T, c3: T): void {
	let r = b3TransposeL<T>(c0, c1, c2, c3);
	v128.store(p, r.c0);
	v128.store(p + stride, r.c1);
	v128.store(p + 2 * stride, r.c2);
	v128.store(p + 3 * stride, r.c3);
}

@inline function add<T>(a: T, b: T): T {
	return f32x4.add(a, b);
}

@inline function sub<T>(a: T, b: T): T {
	return f32x4.sub(a, b);
}

@inline function mul<T>(a: T, b: T): T {
	return f32x4.mul(a, b);
}

// a * x + b * y + c * z
@inline function dot3<T>(a: T, x: T, b: T, y: T, c: T, z: T): T {
	return add(add(mul(a, x), mul(b, y)), mul(c, z));
}

@inline function dot<T>(a: Vec3V<T>, b: Vec3V<T>): T {
	return dot3(a.x, b.x, a.y, b.y, a.z, b.z);
}

@inline function cross<T>(a: Vec3V<T>, b: Vec3V<T>): Vec3V<T> {
	return Vec3V<T>(
		sub(mul(a.y, b.z), mul(a.z, b.y)),
		sub(mul(a.z, b.x), mul(a.x, b.z)),
		sub(mul(a.x, b.y), mul(a.y, b.x))
	);
}

// a + s * b
@inline function mulAdd<T>(a: Vec3V<T>, s: T, b: Vec3V<T>): Vec3V<T> {
	return Vec3V<T>(add(a.x, mul(s, b.x)), add(a.y, mul(s, b.y)), add(a.z, mul(s, b.z)));
}

// a - s * b
@inline function mulSub<T>(a: Vec3V<T>, s: T, b: Vec3V<T>): Vec3V<T> {
	return Vec3V<T>(sub(a.x, mul(s, b.x)), sub(a.y, mul(s, b.y)), sub(a.z, mul(s, b.z)));
}

// Four bodies from the state and sim pointers
export function b3IntegrateVelocities4<T>(state: usize, sim: usize, h: f32, gravity: b3Vec3): void {
	let hV = f32x4.splat(h);
	let one = f32x4.splat(1.0);
	let zero = f32x4.splat(0.0);

	let v = gather<T>(state, STATE);
	let w = gather<T>(state + FS_W, STATE);
	// force and torque.x
	let force = gather<T>(sim + FSIM_FORCE, SIM);
	// torque.y, torque.z, invMass and inertia.cx.x
	let torque = gather<T>(sim + FSIM_TORQUE + 4, SIM);
	let m0 = gather<T>(sim + FSIM_INVINERTIAWORLD, SIM);
	let m4 = gather<T>(sim + FSIM_INVINERTIAWORLD + 16, SIM);
	// invInertiaWorld.cz.z, linearDamping, angularDamping and gravityScale
	let m8 = gather<T>(sim + FSIM_INVINERTIAWORLD + 32, SIM);

	let invMass = torque.c2;
	let linearDamping = f32x4.div(one, add(one, mul(hV, m8.c1)));
	let angularDamping = f32x4.div(one, add(one, mul(hV, m8.c2)));
	let gravityScale = v128.and(m8.c3, f32x4.gt(invMass, zero));

	let s = mul(hV, invMass);
	let t = mul(hV, gravityScale);
	scatter(
		state,
		STATE,
		add(add(mul(s, force.c0), mul(t, f32x4.splat(gravity.x))), mul(linearDamping, v.c0)),
		add(add(mul(s, force.c1), mul(t, f32x4.splat(gravity.y))), mul(linearDamping, v.c1)),
		add(add(mul(s, force.c2), mul(t, f32x4.splat(gravity.z))), mul(linearDamping, v.c2)),
		zero
	);

	let omega = Vec3V<T>(
		add(mul(hV, dot3(m0.c0, force.c3, m0.c3, torque.c0, m4.c2, torque.c1)), mul(angularDamping, w.c0)),
		add(mul(hV, dot3(m0.c1, force.c3, m4.c0, torque.c0, m4.c3, torque.c1)), mul(angularDamping, w.c1)),
		add(mul(hV, dot3(m0.c2, force.c3, m4.c1, torque.c0, m8.c0, torque.c1)), mul(angularDamping, w.c2))
	);

	let gyroBit = i32x4.splat(b3_enableGyroscopicTorque);
	let gyro = i32x4.eq(v128.and(gather<T>(sim + FSIM_CENTER, SIM).c3, gyroBit), gyroBit);
	if (v128.any_true(gyro)) {
		let q0 = gather<T>(sim + FSIM_Q, SIM);
		let dq = gather<T>(state + FS_DQ, STATE);
		// inertia.cy and cz.x, then cz.y and cz.z
		let i3 = gather<T>(sim + FSIM_INERTIA + 12, SIM);
		let i7 = gather<T>(sim + FSIM_INERTIA + 28, SIM);
		let i00 = torque.c3;
		let i01 = i3.c0;
		let i11 = i3.c1;
		let i02 = i3.c3;
		let i12 = i7.c0;
		let i22 = i7.c1;

		let dqV = Vec3V<T>(dq.c0, dq.c1, dq.c2);
		let q0V = Vec3V<T>(q0.c0, q0.c1, q0.c2);
		let qV = mulAdd(mulAdd(cross(dqV, q0V), dq.c3, q0V), q0.c3, dqV);
		let qS = sub(mul(dq.c3, q0.c3), dot(dqV, q0V));

		let two = f32x4.splat(2.0);
		let omega1 = mulAdd(omega, two, cross(qV, mulSub(cross(qV, omega), qS, omega)));
		let omega2 = omega1;

		for (let gyroIteration = 0; gyroIteration < B3_GYROSCOPIC_ITERATIONS; ++gyroIteration) {
			let w1 = omega2.x;
			let w2 = omega2.y;
			let w3 = omega2.z;

			let Iw1 = dot3(i00, w1, i01, w2, i02, w3);
			let Iw2 = dot3(i01, w1, i11, w2, i12, w3);
			let Iw3 = dot3(i02, w1, i12, w2, i22, w3);

			let dX = sub(w1, omega1.x);
			let dY = sub(w2, omega1.y);
			let dZ = sub(w3, omega1.z);
			let b = Vec3V<T>(
				add(dot3(i00, dX, i01, dY, i02, dZ), mul(hV, sub(mul(w2, Iw3), mul(w3, Iw2)))),
				add(dot3(i01, dX, i11, dY, i12, dZ), mul(hV, sub(mul(w3, Iw1), mul(w1, Iw3)))),
				add(dot3(i02, dX, i12, dY, i22, dZ), mul(hV, sub(mul(w1, Iw2), mul(w2, Iw1))))
			);

			let jX = Vec3V<T>(
				add(i00, mul(hV, sub(mul(w2, i02), mul(w3, i01)))),
				add(i01, mul(hV, sub(sub(mul(w3, i00), mul(w1, i02)), Iw3))),
				add(i02, mul(hV, add(sub(mul(w1, i01), mul(w2, i00)), Iw2)))
			);
			let jY = Vec3V<T>(
				add(i01, mul(hV, add(sub(mul(w2, i12), mul(w3, i11)), Iw3))),
				add(i11, mul(hV, sub(mul(w3, i01), mul(w1, i12)))),
				add(i12, mul(hV, sub(sub(mul(w1, i11), mul(w2, i01)), Iw1)))
			);
			let jZ = Vec3V<T>(
				add(i02, mul(hV, sub(sub(mul(w2, i22), mul(w3, i12)), Iw2))),
				add(i12, mul(hV, add(sub(mul(w3, i02), mul(w1, i22)), Iw1))),
				add(i22, mul(hV, sub(mul(w1, i12), mul(w2, i02))))
			);

			// b3Solve3
			let cX = cross(jY, jZ);
			let det = dot(jX, cX);
			let solvable = f32x4.gt(f32x4.abs(det), f32x4.splat(1000.0 * FLT_MIN));
			let invDet = f32x4.div(one, det);
			omega2 = Vec3V<T>(
				sub(w1, v128.and(mul(invDet, dot(cX, b)), solvable)),
				sub(w2, v128.and(mul(invDet, dot(cross(jZ, jX), b)), solvable)),
				sub(w3, v128.and(mul(invDet, dot(cross(jX, jY), b)), solvable))
			);
		}

		let turned = mulAdd(omega2, two, cross(qV, mulAdd(cross(qV, omega2), qS, omega2)));
		omega = Vec3V<T>(
			v128.bitselect(turned.x, omega.x, gyro),
			v128.bitselect(turned.y, omega.y, gyro),
			v128.bitselect(turned.z, omega.z, gyro)
		);
	}
	scatter(state + FS_W, STATE, omega.x, omega.y, omega.z, zero);
}

// Four bodies from the state pointer. False, with nothing written, when a body is locked or over a speed limit.
export function b3IntegratePositions4<T>(state: usize, h: f32, maxLinearSquared: f32, maxAngularSquared: f32): bool {
	let v = gather<T>(state, STATE);
	let w = gather<T>(state + FS_W, STATE);
	let dp = gather<T>(state + FS_DP, STATE);

	let locked = i32x4.ne(v128.and(dp.c3, i32x4.splat(b3_allLocks)), i32x4.splat(0));
	let fast = v128.or(
		f32x4.gt(dot3(v.c0, v.c0, v.c1, v.c1, v.c2, v.c2), f32x4.splat(maxLinearSquared)),
		f32x4.gt(dot3(w.c0, w.c0, w.c1, w.c1, w.c2, w.c2), f32x4.splat(maxAngularSquared))
	);
	if (v128.any_true(v128.or(locked, fast))) {
		return false;
	}

	let hV = f32x4.splat(h);
	let one = f32x4.splat(1.0);
	let half = f32x4.splat(0.5);
	let zero = f32x4.splat(0.0);

	scatter(state + FS_DP, STATE, add(dp.c0, mul(hV, v.c0)), add(dp.c1, mul(hV, v.c1)), add(dp.c2, mul(hV, v.c2)), dp.c3);

	// b3IntegrateRotation; the products with zero keep the signs of zeros
	let q1 = gather<T>(state + FS_DQ, STATE);
	let q1V = Vec3V<T>(q1.c0, q1.c1, q1.c2);
	let turn = Vec3V<T>(mul(half, mul(hV, w.c0)), mul(half, mul(hV, w.c1)), mul(half, mul(hV, w.c2)));
	let qd = mulAdd(mulAdd(cross(turn, q1V), zero, q1V), q1.c3, turn);
	let qdS = sub(mul(zero, q1.c3), dot(turn, q1V));

	let x = add(q1V.x, qd.x);
	let y = add(q1V.y, qd.y);
	let z = add(q1V.z, qd.z);
	let s = add(qdS, q1.c3);
	let lengthSq = add(dot3(x, x, y, y, z, z), mul(s, s));
	let valid = f32x4.gt(lengthSq, f32x4.splat(1000.0 * FLT_MIN));
	let scale = f32x4.div(one, f32x4.sqrt(lengthSq));
	scatter(
		state + FS_DQ,
		STATE,
		v128.and(mul(scale, x), valid),
		v128.and(mul(scale, y), valid),
		v128.and(mul(scale, z), valid),
		v128.bitselect(mul(scale, s), one, valid)
	);
	return true;
}
