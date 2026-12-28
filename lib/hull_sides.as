// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT
// Clips a polygon against the sides of a face. Not in C, which clips by every side. A side with no vertex beyond it
// copies the polygon unchanged, so only the others need to run.

import { b3Cross, b3Normalize, b3Plane, b3Sub, b3Vec3 } from "./math_functions";
import { b3MakePlaneFromNormalAndPoint } from "./math_internal";
import { b3HullData, b3HullSideGroup } from "./collision";
import { b3ClipPolygon, b3ClipVertex } from "./manifold";
import { FLT_MIN } from "./core";
import { b3SetL } from "./simd";

export function b3SetSidePlane(groups: StaticArray<b3HullSideGroup>, side: i32, plane: b3Plane, edge: i32): void {
	ref group = groups[side / 4];
	let lane = side & 3;
	group.normalX[lane] = plane.normal.x;
	group.normalY[lane] = plane.normal.y;
	group.normalZ[lane] = plane.normal.z;
	group.offset[lane] = plane.offset;
	group.edges[lane] = edge;
	group.mask |= 1 << lane;
}

export function b3GetSidePlane(groups: StaticArray<b3HullSideGroup>, side: i32): b3Plane {
	ref group = groups[side / 4];
	let lane = side & 3;
	return b3Plane(b3Vec3(group.normalX[lane], group.normalY[lane], group.normalZ[lane]), group.offset[lane]);
}

// Floats per four edges in b3HullData.edgeRows
export const B3_EDGE_ROWS_STRIDE: i32 = 48;

function b3SetRows(rows: StaticArray<f32>, at: i32, v: b3Vec3): void {
	rows[at] = v.x;
	rows[at + 4] = v.y;
	rows[at + 8] = v.z;
}

/// Fills the edge directions, edge rows and side planes. Call it after any change to the points, edges, faces or planes.
export function b3UpdateHullSides(hull: b3HullData): void {
	let points = hull.points;
	let edges = hull.edges;
	let faces = hull.faces;

	let directions = new StaticArray<b3Vec3>(hull.edgeCount);
	for (let i = 0; i < hull.edgeCount; ++i) {
		directions[i] = b3Normalize(b3Sub(points[edges[edges[i].twin].origin], points[edges[i].origin]));
	}

	let starts = new StaticArray<i32>(hull.faceCount + 1);
	let groupCount = 0;
	for (let i = 0; i < hull.faceCount; ++i) {
		starts[i] = groupCount;
		let sideCount = 0;
		let edgeIndex = <i32>faces[i].edge;
		do {
			sideCount += 1;
			edgeIndex = <i32>edges[edgeIndex].next;
		} while (edgeIndex != <i32>faces[i].edge);
		groupCount += (sideCount + 3) / 4;
	}
	starts[hull.faceCount] = groupCount;

	let groups = new StaticArray<b3HullSideGroup>(groupCount);
	for (let i = 0; i < hull.faceCount; ++i) {
		let side = 4 * starts[i];
		let edgeIndex = <i32>faces[i].edge;
		do {
			let binormal = b3Cross(directions[edgeIndex], hull.planes[i].normal);
			let plane = b3MakePlaneFromNormalAndPoint(binormal, points[edges[edgeIndex].origin]);
			b3SetSidePlane(groups, side, plane, edgeIndex);
			side += 1;
			edgeIndex = <i32>edges[edgeIndex].next;
		} while (edgeIndex != <i32>faces[i].edge);
	}

	let edgeRows = new StaticArray<f32>(B3_EDGE_ROWS_STRIDE * ((hull.edgeCount / 2 + 3) / 4));
	for (let i = 0; i < hull.edgeCount; i += 2) {
		let edge = edges[i];
		let twin = edges[i + 1];
		let at = B3_EDGE_ROWS_STRIDE * (i / 8) + ((i / 2) & 3);
		b3SetRows(edgeRows, at, hull.planes[edge.face].normal);
		b3SetRows(edgeRows, at + 12, hull.planes[twin.face].normal);
		b3SetRows(edgeRows, at + 24, b3Sub(points[twin.origin], points[edge.origin]));
		b3SetRows(edgeRows, at + 36, points[edge.origin]);
	}

	hull.edgeRows = edgeRows;
	hull.edgeDirections = directions;
	hull.sideStarts = starts;
	hull.sideGroups = groups;
}

// A bit per side with a vertex that is not behind it. The scalar build clips by every side, as C does.
@unchecked
export function b3FindCuttingSides(polygon: StaticArray<b3ClipVertex>, count: i32, groups: StaticArray<b3HullSideGroup>, index: i32): i32 {
	let mask = groups[index].mask;
	if (ASC_FEATURE_SIMD) {
		let group = changetype<usize>(groups) + <usize>index * sizeof<b3HullSideGroup>();
		let normalX = v128.load(group + offsetof<b3HullSideGroup>("normalX"));
		let normalY = v128.load(group + offsetof<b3HullSideGroup>("normalY"));
		let normalZ = v128.load(group + offsetof<b3HullSideGroup>("normalZ"));
		let offset = v128.load(group + offsetof<b3HullSideGroup>("offset"));
		let behind = i32x4.splat(-1);
		for (let i = 0; i < count; ++i) {
			let position = polygon[i].position;
			let x = f32x4.mul(normalX, f32x4.splat(position.x));
			let y = f32x4.mul(normalY, f32x4.splat(position.y));
			let z = f32x4.mul(normalZ, f32x4.splat(position.z));
			let distance = f32x4.sub(f32x4.add(f32x4.add(x, y), z), offset);
			behind = v128.and(behind, f32x4.le(distance, f32x4.splat(0.0)));
		}
		return ~i32x4.bitmask(behind) & mask;
	}
	return mask;
}

/// Clips polygon by the sides of groups start up to end. Returns 0 once fewer than minCount vertices are left, and a
/// negative count when the result is in spare.
@unchecked
export function b3ClipPolygonToSides(
	polygon: StaticArray<b3ClipVertex>,
	spare: StaticArray<b3ClipVertex>,
	count: i32,
	groups: StaticArray<b3HullSideGroup>,
	start: i32,
	end: i32,
	refPlane: b3Plane,
	minCount: i32,
): i32 {
	let input = polygon;
	let output = spare;
	for (let i = start; i < end; ++i) {
		let sides = b3FindCuttingSides(input, count, groups, i);
		while (sides != 0) {
			let side = ctz(sides);
			count = b3ClipPolygon(output, input, count, b3GetSidePlane(groups, 4 * i + side), groups[i].edges[side], refPlane);
			if (count < minCount) {
				return 0;
			}
			let swap = output;
			output = input;
			input = swap;
			let later = groups[i].mask & (-2 << side);
			sides = later != 0 ? b3FindCuttingSides(input, count, groups, i) & later : 0;
		}
	}
	return input == polygon ? count : -count;
}

/// Sets groups[0] to the side planes of a triangle with the given edges
@unchecked
export function b3SetTriangleSides(
	groups: StaticArray<b3HullSideGroup>,
	points: FixedArray<b3Vec3, 3>,
	edges: FixedArray<b3Vec3, 3>,
	normal: b3Vec3,
): void {
	if (ASC_FEATURE_SIMD) {
		let ex = b3SetL<v128>(edges[0].x, edges[1].x, edges[2].x, 0.0);
		let ey = b3SetL<v128>(edges[0].y, edges[1].y, edges[2].y, 0.0);
		let ez = b3SetL<v128>(edges[0].z, edges[1].z, edges[2].z, 0.0);
		let nx = f32x4.splat(normal.x);
		let ny = f32x4.splat(normal.y);
		let nz = f32x4.splat(normal.z);
		let x = f32x4.sub(f32x4.mul(ey, nz), f32x4.mul(ez, ny));
		let y = f32x4.sub(f32x4.mul(ez, nx), f32x4.mul(ex, nz));
		let z = f32x4.sub(f32x4.mul(ex, ny), f32x4.mul(ey, nx));

		// b3Normalize
		let lengthSquared = f32x4.add(f32x4.add(f32x4.mul(x, x), f32x4.mul(y, y)), f32x4.mul(z, z));
		let valid = f32x4.gt(lengthSquared, f32x4.splat(1000.0 * FLT_MIN));
		let s = f32x4.div(f32x4.splat(1.0), f32x4.sqrt(lengthSquared));
		x = v128.and(f32x4.mul(s, x), valid);
		y = v128.and(f32x4.mul(s, y), valid);
		z = v128.and(f32x4.mul(s, z), valid);

		let px = b3SetL<v128>(points[0].x, points[1].x, points[2].x, 0.0);
		let py = b3SetL<v128>(points[0].y, points[1].y, points[2].y, 0.0);
		let pz = b3SetL<v128>(points[0].z, points[1].z, points[2].z, 0.0);
		let offset = f32x4.add(f32x4.add(f32x4.mul(x, px), f32x4.mul(y, py)), f32x4.mul(z, pz));

		let group = changetype<usize>(groups);
		v128.store(group + offsetof<b3HullSideGroup>("normalX"), x);
		v128.store(group + offsetof<b3HullSideGroup>("normalY"), y);
		v128.store(group + offsetof<b3HullSideGroup>("normalZ"), z);
		v128.store(group + offsetof<b3HullSideGroup>("offset"), offset);
		return;
	}

	for (let i = 0; i < 3; ++i) {
		let sideNormal = b3Normalize(b3Cross(edges[i], normal));
		b3SetSidePlane(groups, i, b3MakePlaneFromNormalAndPoint(sideNormal, points[i]), i);
	}
}
