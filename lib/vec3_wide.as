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
