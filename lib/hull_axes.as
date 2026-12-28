// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT
//
// The separating axis search of convex_manifold.as over real vector lanes, for SIMD builds only. Each function does
// the float operations of the code it stands in for in the same order. Hull indices are in range by construction.

import { b3HullData, b3HullHalfEdge, b3_edgePairAxis } from "./collision";
import { b3AxisQuery } from "./manifold";
import { b3Matrix3, b3Plane, b3Vec3 } from "./math_functions";
import { b3DotL, b3LaneL, b3SetLoadL, b3TransposeL } from "./simd";

const FLT_INF: f32 = reinterpret<f32>(0x7f800000);
const HE_ORIGIN = offsetof<b3HullHalfEdge>("origin");
const HE_FACE = offsetof<b3HullHalfEdge>("face");

// Bytes of the thirteen rows that hold four edges of A: two normals, the edge vector, its origin and the tolerance
const B3_AXIS_ROW_BYTES: usize = 13 * 16;

// dot(n, d) for count vectors stored as x, y and z arrays of stride floats
export function b3DotSoaWide(soa: usize, stride: i32, count: i32, d: b3Vec3, out: usize): void {
	if (ASC_FEATURE_SIMD) {
		let yOffset = <usize>stride * 4;
		let zOffset = 2 * yOffset;
		let dX = f32x4.splat(d.x);
		let dY = f32x4.splat(d.y);
		let dZ = f32x4.splat(d.z);
		let end = soa + <usize>count * 4;
		for (; soa < end; soa += 16, out += 16) {
			v128.store(out, b3DotL<v128>(v128.load(soa), v128.load(soa + yOffset), v128.load(soa + zOffset), dX, dY, dZ));
		}
	}
}

// The support search of b3GetSupportWide
export function b3FindSupportWide(soa: usize, stride: i32, count: i32, normal: b3Vec3, bias: f32, bitCount: i32): i32 {
	if (ASC_FEATURE_SIMD) {
		let mask = (1 << bitCount) - 1;
		let yOffset = <usize>stride * 4;
		let zOffset = 2 * yOffset;
		let nX = f32x4.splat(normal.x);
		let nY = f32x4.splat(normal.y);
		let nZ = f32x4.splat(normal.z);
		let biasW = f32x4.splat(bias);
		let keep = i32x4.splat(~mask);
		let index = i32x4.replace_lane(i32x4.replace_lane(i32x4.replace_lane(i32x4.splat(0), 1, 1), 2, 2), 3, 3);
		let four = i32x4.splat(4);
		let best = f32x4.splat(FLT_INF);
		let end = soa + <usize>count * 4;
		for (; soa < end; soa += 16) {
			let d = b3DotL<v128>(nX, nY, nZ, v128.load(soa), v128.load(soa + yOffset), v128.load(soa + zOffset));
			let value = v128.or(v128.and(f32x4.sub(biasW, d), keep), index);
			best = f32x4.pmin(value, best);
			index = i32x4.add(index, four);
		}
		best = f32x4.pmin(best, v128.shuffle<f32>(best, best, 2, 3, 0, 1));
		best = f32x4.pmin(best, v128.shuffle<f32>(best, best, 1, 0, 3, 2));
		return i32x4.extract_lane(best, 0) & mask;
	}
	return 0;
}

// b3TestEdgeCandidateSorted on the whole groups of four edges. Returns how many edges it kept.
export function b3FindEdgeCandidatesWide(
	hull: b3HullData,
	planeSeparations: usize,
	bound: f32,
	parallelTolerance: f32,
	edgeIndices: usize,
): i32 {
	if (ASC_FEATURE_SIMD) {
		let count = (hull.edgeCount >> 1) & ~3;
		let halfEdges = changetype<usize>(hull.edges) + HE_FACE;
		let cosines = changetype<usize>(hull.edgeCosines);
		let boundW = f32x4.splat(bound);
		let one = f32x4.splat(1.0);
		let zero = f32x4.splat(0.0);
		let tolerance = f32x4.splat(parallelTolerance);
		let kept = edgeIndices;
		for (let i = 0; i < count; i += 4) {
			let a1 = b3SetLoadL<v128>(
				planeSeparations + <usize>load<u8>(halfEdges) * 4,
				planeSeparations + <usize>load<u8>(halfEdges + 8) * 4,
				planeSeparations + <usize>load<u8>(halfEdges + 16) * 4,
				planeSeparations + <usize>load<u8>(halfEdges + 24) * 4,
			);
			let a2 = b3SetLoadL<v128>(
				planeSeparations + <usize>load<u8>(halfEdges + 4) * 4,
				planeSeparations + <usize>load<u8>(halfEdges + 12) * 4,
				planeSeparations + <usize>load<u8>(halfEdges + 20) * 4,
				planeSeparations + <usize>load<u8>(halfEdges + 28) * 4,
			);
			let c = v128.load(cosines);
			let hi = f32x4.pmax(a2, a1);
			let lo = f32x4.pmin(a2, a1);
			let u = f32x4.sub(lo, f32x4.mul(c, hi));
			let s = f32x4.sub(one, f32x4.mul(c, c));
			let boundTerm = f32x4.mul(f32x4.sub(boundW, hi), f32x4.add(boundW, hi));
			let beatsBound = v128.or(f32x4.ge(f32x4.mul(u, u), f32x4.mul(boundTerm, s)), f32x4.lt(s, tolerance));
			let candidates = i32x4.bitmask(v128.or(f32x4.ge(hi, boundW), v128.and(f32x4.ge(u, zero), beatsBound)));
			for (; candidates != 0; candidates &= candidates - 1) {
				store<i32>(kept, 2 * (i + ctz(candidates)));
				kept += 4;
			}
			halfEdges += 32;
			cosines += 16;
		}
		return <i32>((kept - edgeIndices) >> 2);
	}
	return 0;
}

// out = -(R * v + p) over an SoA stream, or -(R * v) for normals. The outputs are three arrays.
export function b3NegativeTransformWide(
	R: b3Matrix3,
	p: b3Vec3,
	soa: usize,
	stride: i32,
	count: i32,
	outX: usize,
	outY: usize,
	outZ: usize,
	isPoint: bool,
): void {
	if (ASC_FEATURE_SIMD) {
		let yOffset = <usize>stride * 4;
		let zOffset = 2 * yOffset;
		let xx = f32x4.splat(R.cx.x);
		let xy = f32x4.splat(R.cx.y);
		let xz = f32x4.splat(R.cx.z);
		let yx = f32x4.splat(R.cy.x);
		let yy = f32x4.splat(R.cy.y);
		let yz = f32x4.splat(R.cy.z);
		let zx = f32x4.splat(R.cz.x);
		let zy = f32x4.splat(R.cz.y);
		let zz = f32x4.splat(R.cz.z);
		let size = <usize>count * 4;
		for (let at: usize = 0; at < size; at += 16) {
			let vX = v128.load(soa + at);
			let vY = v128.load(soa + yOffset + at);
			let vZ = v128.load(soa + zOffset + at);
			let x = b3DotL<v128>(xx, yx, zx, vX, vY, vZ);
			let y = b3DotL<v128>(xy, yy, zy, vX, vY, vZ);
			let z = b3DotL<v128>(xz, yz, zz, vX, vY, vZ);
			if (isPoint) {
				x = f32x4.add(x, f32x4.splat(p.x));
				y = f32x4.add(y, f32x4.splat(p.y));
				z = f32x4.add(z, f32x4.splat(p.z));
			}
			v128.store(outX + at, f32x4.neg(x));
			v128.store(outY + at, f32x4.neg(y));
			v128.store(outZ + at, f32x4.neg(z));
		}
	}
}

// Gathers the candidate edges of A into rows. The indices need room for three more, which repeat the last edge: a
// repeat never beats the edge before it.
export function b3LoadEdgeRowsWide(
	hull: b3HullData,
	vertexStride: i32,
	edgeIndices: usize,
	count: i32,
	squaredTolerance: f32,
	rows: usize,
): void {
	if (ASC_FEATURE_SIMD) {
		let halfEdges = changetype<usize>(hull.edges);
		let planes = changetype<usize>(hull.planes);
		let soa = changetype<usize>(hull.soaVertices);
		let yOffset = <usize>vertexStride * 4;
		let zOffset = 2 * yOffset;
		let tolerance = f32x4.splat(squaredTolerance);

		let end = edgeIndices + <usize>count * 4;
		let last = load<i32>(end - 4);
		store<i32>(end, last);
		store<i32>(end + 4, last);
		store<i32>(end + 8, last);

		for (; edgeIndices < end; edgeIndices += 16, rows += B3_AXIS_ROW_BYTES) {
			let e0 = halfEdges + <usize>load<i32>(edgeIndices) * sizeof<b3HullHalfEdge>();
			let e1 = halfEdges + <usize>load<i32>(edgeIndices + 4) * sizeof<b3HullHalfEdge>();
			let e2 = halfEdges + <usize>load<i32>(edgeIndices + 8) * sizeof<b3HullHalfEdge>();
			let e3 = halfEdges + <usize>load<i32>(edgeIndices + 12) * sizeof<b3HullHalfEdge>();

			let n0 = b3TransposeL<v128>(
				v128.load(planes + <usize>load<u8>(e0 + HE_FACE) * sizeof<b3Plane>()),
				v128.load(planes + <usize>load<u8>(e1 + HE_FACE) * sizeof<b3Plane>()),
				v128.load(planes + <usize>load<u8>(e2 + HE_FACE) * sizeof<b3Plane>()),
				v128.load(planes + <usize>load<u8>(e3 + HE_FACE) * sizeof<b3Plane>()),
			);
			let twin = sizeof<b3HullHalfEdge>();
			let n1 = b3TransposeL<v128>(
				v128.load(planes + <usize>load<u8>(e0 + twin + HE_FACE) * sizeof<b3Plane>()),
				v128.load(planes + <usize>load<u8>(e1 + twin + HE_FACE) * sizeof<b3Plane>()),
				v128.load(planes + <usize>load<u8>(e2 + twin + HE_FACE) * sizeof<b3Plane>()),
				v128.load(planes + <usize>load<u8>(e3 + twin + HE_FACE) * sizeof<b3Plane>()),
			);
			v128.store(rows, n0.c0);
			v128.store(rows + 16, n0.c1);
			v128.store(rows + 32, n0.c2);
			v128.store(rows + 48, n1.c0);
			v128.store(rows + 64, n1.c1);
			v128.store(rows + 80, n1.c2);

			let p0 = soa + <usize>load<u8>(e0 + HE_ORIGIN) * 4;
			let p1 = soa + <usize>load<u8>(e1 + HE_ORIGIN) * 4;
			let p2 = soa + <usize>load<u8>(e2 + HE_ORIGIN) * 4;
			let p3 = soa + <usize>load<u8>(e3 + HE_ORIGIN) * 4;
			let q0 = soa + <usize>load<u8>(e0 + twin + HE_ORIGIN) * 4;
			let q1 = soa + <usize>load<u8>(e1 + twin + HE_ORIGIN) * 4;
			let q2 = soa + <usize>load<u8>(e2 + twin + HE_ORIGIN) * 4;
			let q3 = soa + <usize>load<u8>(e3 + twin + HE_ORIGIN) * 4;
			let vX = b3SetLoadL<v128>(p0, p1, p2, p3);
			let vY = b3SetLoadL<v128>(p0 + yOffset, p1 + yOffset, p2 + yOffset, p3 + yOffset);
			let vZ = b3SetLoadL<v128>(p0 + zOffset, p1 + zOffset, p2 + zOffset, p3 + zOffset);
			let dX = f32x4.sub(b3SetLoadL<v128>(q0, q1, q2, q3), vX);
			let dY = f32x4.sub(b3SetLoadL<v128>(q0 + yOffset, q1 + yOffset, q2 + yOffset, q3 + yOffset), vY);
			let dZ = f32x4.sub(b3SetLoadL<v128>(q0 + zOffset, q1 + zOffset, q2 + zOffset, q3 + zOffset), vZ);
			v128.store(rows + 96, dX);
			v128.store(rows + 112, dY);
			v128.store(rows + 128, dZ);
			v128.store(rows + 144, vX);
			v128.store(rows + 160, vY);
			v128.store(rows + 176, vZ);
			v128.store(rows + 192, f32x4.mul(tolerance, b3DotL<v128>(dX, dY, dZ, dX, dY, dZ)));
		}
	}
}

@inline function b3LoadSoaPoint(x: usize, y: usize, z: usize, index: usize): b3Vec3 {
	return b3Vec3(load<f32>(x + index * 4), load<f32>(y + index * 4), load<f32>(z + index * 4));
}

// The lane loop over edge pairs of convex_manifold_wide.inl. The normals and points of B are in the space of A and negated.
export function b3TestEdgePairsWide(
	res: ref b3AxisQuery,
	rows: usize,
	edgeIndicesA: usize,
	na: i32,
	hullB: b3HullData,
	edgeIndicesB: usize,
	nb: i32,
	normalsX: usize,
	normalsY: usize,
	normalsZ: usize,
	pointsX: usize,
	pointsY: usize,
	pointsZ: usize,
	linearSlop: f32,
	limit: f32,
): void {
	if (ASC_FEATURE_SIMD) {
		let halfEdgesB = changetype<usize>(hullB.edges);
		let rowEnd = rows + <usize>((na + 3) >> 2) * B3_AXIS_ROW_BYTES;
		// This tolerance can skip edges shorter than 1cm.
		let epsilon = f32x4.splat(-linearSlop * linearSlop);
		let one = f32x4.splat(1.0);
		let best = f32x4.splat(res.edge.separation);

		for (let j = 0; j < nb; ++j) {
			let edgeB = load<i32>(edgeIndicesB + <usize>j * 4);
			let edge = halfEdgesB + <usize>edgeB * sizeof<b3HullHalfEdge>();
			let twin = edge + sizeof<b3HullHalfEdge>();
			let c = b3LoadSoaPoint(normalsX, normalsY, normalsZ, load<u8>(edge + HE_FACE));
			let d = b3LoadSoaPoint(normalsX, normalsY, normalsZ, load<u8>(twin + HE_FACE));
			let p = b3LoadSoaPoint(pointsX, pointsY, pointsZ, load<u8>(edge + HE_ORIGIN));
			let q = b3LoadSoaPoint(pointsX, pointsY, pointsZ, load<u8>(twin + HE_ORIGIN));
			let cX = f32x4.splat(c.x);
			let cY = f32x4.splat(c.y);
			let cZ = f32x4.splat(c.z);
			let dX = f32x4.splat(d.x);
			let dY = f32x4.splat(d.y);
			let dZ = f32x4.splat(d.z);
			let dcX = f32x4.splat(q.x - p.x);
			let dcY = f32x4.splat(q.y - p.y);
			let dcZ = f32x4.splat(q.z - p.z);

			for (let row = rows; row < rowEnd; row += B3_AXIS_ROW_BYTES) {
				let eX = v128.load(row + 96);
				let eY = v128.load(row + 112);
				let eZ = v128.load(row + 128);
				let cba = b3DotL<v128>(cX, cY, cZ, eX, eY, eZ);
				let dba = b3DotL<v128>(dX, dY, dZ, eX, eY, eZ);
				let adc = b3DotL<v128>(v128.load(row), v128.load(row + 16), v128.load(row + 32), dcX, dcY, dcZ);
				let bdc = b3DotL<v128>(v128.load(row + 48), v128.load(row + 64), v128.load(row + 80), dcX, dcY, dcZ);

				// Gauss map arc crossing test, then reject near parallel edges
				let crossing = v128.and(
					v128.and(f32x4.lt(f32x4.mul(cba, dba), epsilon), f32x4.lt(f32x4.mul(adc, bdc), epsilon)),
					f32x4.lt(f32x4.mul(cba, bdc), epsilon),
				);
				let sine = f32x4.pmax(f32x4.mul(dba, dba), f32x4.mul(cba, cba));
				let mask = v128.and(crossing, f32x4.gt(sine, v128.load(row + 192)));
				if (v128.any_true(mask) == false) {
					continue;
				}

				let t = f32x4.div(f32x4.neg(cba), f32x4.sub(dba, cba));
				let nX = f32x4.add(cX, f32x4.mul(t, f32x4.sub(dX, cX)));
				let nY = f32x4.add(cY, f32x4.mul(t, f32x4.sub(dY, cY)));
				let nZ = f32x4.add(cZ, f32x4.mul(t, f32x4.sub(dZ, cZ)));
				let inv = f32x4.div(one, f32x4.sqrt(b3DotL<v128>(nX, nY, nZ, nX, nY, nZ)));
				nX = f32x4.mul(inv, nX);
				nY = f32x4.mul(inv, nY);
				nZ = f32x4.mul(inv, nZ);
				let separation = f32x4.neg(
					b3DotL<v128>(
						f32x4.add(v128.load(row + 144), f32x4.splat(p.x)),
						f32x4.add(v128.load(row + 160), f32x4.splat(p.y)),
						f32x4.add(v128.load(row + 176), f32x4.splat(p.z)),
						nX,
						nY,
						nZ,
					),
				);

				// In lane order, so ties keep the first edge and the early out takes the first over the limit
				let improved = i32x4.bitmask(v128.and(mask, f32x4.gt(separation, best)));
				for (; improved != 0; improved &= improved - 1) {
					let lane = ctz(improved);
					let s = b3LaneL<v128>(separation, lane);
					if (s <= res.edge.separation) {
						continue;
					}
					res.edge.normal = b3Vec3(b3LaneL<v128>(nX, lane), b3LaneL<v128>(nY, lane), b3LaneL<v128>(nZ, lane));
					res.edge.separation = s;
					let block = <usize>(row - rows) / B3_AXIS_ROW_BYTES;
					res.edge.indexA = load<i32>(edgeIndicesA + (4 * block + <usize>lane) * 4);
					res.edge.indexB = edgeB;
					best = f32x4.splat(s);
					if (s > limit) {
						res.separatedFeature = b3_edgePairAxis;
						return;
					}
				}
			}
		}
	}
}
