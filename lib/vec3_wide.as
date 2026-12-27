// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT
// Vector math on four lanes for the wide body and joint kernels. T is v128, generic only so a build without SIMD
// never compiles it.

import { b3ColumnsL, b3TransposeL } from "./simd";

export struct Vec3V<T> {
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
@inline export function gather<T>(p: usize, stride: usize): b3ColumnsL<T> {
	return b3TransposeL<T>(v128.load(p), v128.load(p + stride), v128.load(p + 2 * stride), v128.load(p + 3 * stride));
}

@inline export function scatter<T>(p: usize, stride: usize, c0: T, c1: T, c2: T, c3: T): void {
	let r = b3TransposeL<T>(c0, c1, c2, c3);
	v128.store(p, r.c0);
	v128.store(p + stride, r.c1);
	v128.store(p + 2 * stride, r.c2);
	v128.store(p + 3 * stride, r.c3);
}

@inline export function add<T>(a: T, b: T): T {
	return f32x4.add(a, b);
}

@inline export function sub<T>(a: T, b: T): T {
	return f32x4.sub(a, b);
}

@inline export function mul<T>(a: T, b: T): T {
	return f32x4.mul(a, b);
}

// a * x + b * y + c * z
@inline export function dot3<T>(a: T, x: T, b: T, y: T, c: T, z: T): T {
	return add(add(mul(a, x), mul(b, y)), mul(c, z));
}

@inline export function dot<T>(a: Vec3V<T>, b: Vec3V<T>): T {
	return dot3(a.x, b.x, a.y, b.y, a.z, b.z);
}

@inline export function cross<T>(a: Vec3V<T>, b: Vec3V<T>): Vec3V<T> {
	return Vec3V<T>(
		sub(mul(a.y, b.z), mul(a.z, b.y)),
		sub(mul(a.z, b.x), mul(a.x, b.z)),
		sub(mul(a.x, b.y), mul(a.y, b.x))
	);
}

@inline export function addVec<T>(a: Vec3V<T>, b: Vec3V<T>): Vec3V<T> {
	return Vec3V<T>(add(a.x, b.x), add(a.y, b.y), add(a.z, b.z));
}

@inline export function subVec<T>(a: Vec3V<T>, b: Vec3V<T>): Vec3V<T> {
	return Vec3V<T>(sub(a.x, b.x), sub(a.y, b.y), sub(a.z, b.z));
}

@inline export function negVec<T>(a: Vec3V<T>): Vec3V<T> {
	return Vec3V<T>(f32x4.neg(a.x), f32x4.neg(a.y), f32x4.neg(a.z));
}

@inline export function scale<T>(s: T, a: Vec3V<T>): Vec3V<T> {
	return Vec3V<T>(mul(s, a.x), mul(s, a.y), mul(s, a.z));
}

// mask ? a : b
@inline export function select<T>(mask: T, a: T, b: T): T {
	return v128.bitselect(a, b, mask);
}

@inline export function selectVec<T>(mask: T, a: Vec3V<T>, b: Vec3V<T>): Vec3V<T> {
	return Vec3V<T>(select(mask, a.x, b.x), select(mask, a.y, b.y), select(mask, a.z, b.z));
}

// a + s * b
@inline export function mulAdd<T>(a: Vec3V<T>, s: T, b: Vec3V<T>): Vec3V<T> {
	return Vec3V<T>(add(a.x, mul(s, b.x)), add(a.y, mul(s, b.y)), add(a.z, mul(s, b.z)));
}

// a - s * b
@inline export function mulSub<T>(a: Vec3V<T>, s: T, b: Vec3V<T>): Vec3V<T> {
	return Vec3V<T>(sub(a.x, mul(s, b.x)), sub(a.y, mul(s, b.y)), sub(a.z, mul(s, b.z)));
}

// The columns times (x, y, z)
@inline export function rotate<T>(cX: Vec3V<T>, cY: Vec3V<T>, cZ: Vec3V<T>, x: T, y: T, z: T): Vec3V<T> {
	return Vec3V<T>(dot3(cX.x, x, cY.x, y, cZ.x, z), dot3(cX.y, x, cY.y, y, cZ.y, z), dot3(cX.z, x, cY.z, y, cZ.z, z));
}

export struct QuatV<T> {
	v: Vec3V<T>;
	s: T;
	constructor(v: Vec3V<T>, s: T) {
		this.v = v;
		this.s = s;
	}
}

@inline export function dotQuat<T>(a: QuatV<T>, b: QuatV<T>): T {
	return add(dot(a.v, b.v), mul(a.s, b.s));
}

@inline export function mulQuat<T>(a: QuatV<T>, b: QuatV<T>): QuatV<T> {
	return QuatV<T>(mulAdd(mulAdd(cross(a.v, b.v), a.s, b.v), b.s, a.v), sub(mul(a.s, b.s), dot(a.v, b.v)));
}

// conjugate(a) * b
@inline export function invMulQuat<T>(a: QuatV<T>, b: QuatV<T>): QuatV<T> {
	return QuatV<T>(mulSub(mulAdd(cross(b.v, a.v), a.s, b.v), b.s, a.v), add(mul(a.s, b.s), dot(a.v, b.v)));
}

@inline export function rotateVec<T>(q: QuatV<T>, v: Vec3V<T>): Vec3V<T> {
	return mulAdd(v, f32x4.splat(2.0), cross(q.v, mulAdd(cross(q.v, v), q.s, v)));
}

@inline export function negateQuatIf<T>(mask: T, q: QuatV<T>): QuatV<T> {
	return QuatV<T>(selectVec(mask, negVec(q.v), q.v), select(mask, f32x4.neg(q.s), q.s));
}

// b3AbsFloat, which keeps negative zero
@inline function absFloat<T>(a: T): T {
	return select(f32x4.lt(a, f32x4.splat(0.0)), f32x4.neg(a), a);
}

// b3Atan2 of lib/math_functions.as
export function atan2<T>(y: T, x: T): T {
	let zero = f32x4.splat(0.0);
	let ax = absFloat(x);
	let ay = absFloat(y);
	let steep = f32x4.gt(ay, ax);
	let a = f32x4.div(select(steep, ax, ay), select(steep, ay, ax));
	let s = mul(a, a);
	let c = mul(s, a);
	let q = mul(s, s);
	let r = add(mul(f32x4.splat(0.024840285), q), f32x4.splat(0.18681418));
	let t = sub(mul(f32x4.splat(-0.094097948), q), f32x4.splat(0.33213072));
	r = add(mul(add(mul(r, s), t), c), a);
	r = select(steep, sub(f32x4.splat(1.57079637), r), r);
	r = select(f32x4.lt(x, zero), sub(f32x4.splat(3.14159274), r), r);
	r = select(f32x4.lt(y, zero), f32x4.neg(r), r);
	return v128.andnot(r, v128.and(f32x4.eq(x, zero), f32x4.eq(y, zero)));
}

// b3GetTwistAngle
@inline export function twistAngle<T>(q: QuatV<T>): T {
	let flip = f32x4.lt(q.s, f32x4.splat(0.0));
	return mul(atan2(select(flip, f32x4.neg(q.v.z), q.v.z), select(flip, f32x4.neg(q.s), q.s)), f32x4.splat(2.0));
}

// b3GetSwingAngle
@inline export function swingAngle<T>(q: QuatV<T>): T {
	let x = f32x4.sqrt(add(mul(q.v.z, q.v.z), mul(q.s, q.s)));
	let y = f32x4.sqrt(add(mul(q.v.x, q.v.x), mul(q.v.y, q.v.y)));
	return mul(f32x4.splat(2.0), atan2(y, x));
}
