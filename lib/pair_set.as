// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT
// The set of shape pairs that have a contact, where C has a b3HashSet. Not in C.

import { B3_ASSERT } from "./core";
import { B3_SHAPE_POWER } from "./constants";
import { b3MaxInt } from "./math_functions";
import { B3_CHILD_MASK, B3_SHAPE_MASK, b3AddKey, b3ContainsKey, b3CreateSet, b3HashSet, b3RemoveKey } from "./table";

// A row is 128 bytes: the partners plus one, how many there are, and how many pairs did not fit
const B3_ROW_WORDS: i32 = 32;
const B3_ROW_PARTNERS: i32 = 30;
const ROW_COUNT: usize = 4 * 30;
const ROW_FAR: usize = 4 * 31;

export class b3PairSet {
	// A pair is in the row of its greater shape
	rows: StaticArray<u32> = new StaticArray<u32>(0);
	nearCount: i32 = 0;

	// Pairs of compound children, and those a full row has no room for
	far: b3HashSet;

	constructor(capacity: i32) {
		this.far = b3CreateSet(capacity);
	}

	get count(): i32 {
		return this.nearCount + <i32>this.far.count;
	}
}

@inline function b3GreaterShape(key: u64): i32 {
	return <i32>((key >> <u64>(64 - 2 * B3_SHAPE_POWER)) & <u64>B3_SHAPE_MASK);
}

@inline function b3LesserPartner(key: u64): u32 {
	return <u32>((key >> <u64>(64 - B3_SHAPE_POWER)) & <u64>B3_SHAPE_MASK) + 1;
}

@inline function b3RowAt(set: b3PairSet, shapeId: i32): usize {
	return changetype<usize>(set.rows) + <usize>shapeId * 4 * B3_ROW_WORDS;
}

// The words past the count are 0, which is no partner
@inline function b3RowHas(row: usize, partner: u32): bool {
	let end = row + <usize>load<i32>(row + ROW_COUNT) * 4;
	if (ASC_FEATURE_SIMD) {
		let wanted = i32x4.splat(<i32>partner);
		for (let p = row; p < <usize>end; p = <usize>(p + 16)) {
			// The last vector also holds the counts, which are masked out
			let same = i32x4.eq(v128.load(p), wanted);
			if (p == <usize>(row + ROW_COUNT - 8)) {
				same = i32x4.replace_lane(i32x4.replace_lane(same, 2, 0), 3, 0);
			}
			if (v128.any_true(same)) {
				return true;
			}
		}
		return false;
	}
	for (let p = row; p < <usize>end; p = <usize>(p + 4)) {
		if (load<u32>(p) == partner) {
			return true;
		}
	}
	return false;
}

// Whether two shapes have a contact, neither being a compound
@inline export function b3ContainsShapePair(set: b3PairSet, lesser: i32, greater: i32): bool {
	B3_ASSERT(lesser < greater);
	if (greater * B3_ROW_WORDS >= set.rows.length) {
		return false;
	}
	let row = b3RowAt(set, greater);
	if (b3RowHas(row, <u32>lesser + 1)) {
		return true;
	}
	return load<i32>(row + ROW_FAR) != 0 && b3ContainsFar(set, lesser, greater);
}

function b3ContainsFar(set: b3PairSet, lesser: i32, greater: i32): bool {
	return b3ContainsKey(set.far, (<u64>lesser << <u64>(64 - B3_SHAPE_POWER)) | (<u64>greater << <u64>(64 - 2 * B3_SHAPE_POWER)));
}

export function b3ContainsPair(set: b3PairSet, key: u64): bool {
	if ((key & <u64>B3_CHILD_MASK) != 0) {
		return b3ContainsKey(set.far, key);
	}
	return b3ContainsShapePair(set, <i32>b3LesserPartner(key) - 1, b3GreaterShape(key));
}

export function b3AddPair(set: b3PairSet, key: u64): void {
	if ((key & <u64>B3_CHILD_MASK) != 0) {
		b3AddKey(set.far, key);
		return;
	}

	let greater = b3GreaterShape(key);
	let wordCount = (greater + 1) * B3_ROW_WORDS;
	if (set.rows.length < wordCount) {
		let rows = new StaticArray<u32>(b3MaxInt(wordCount, 2 * set.rows.length));
		memory.copy(changetype<usize>(rows), changetype<usize>(set.rows), <usize>set.rows.length * 4);
		set.rows = rows;
	}

	let row = b3RowAt(set, greater);
	let count = load<i32>(row + ROW_COUNT);
	if (count < B3_ROW_PARTNERS) {
		store<u32>(row + <usize>count * 4, b3LesserPartner(key));
		store<i32>(row + ROW_COUNT, count + 1);
		set.nearCount += 1;
	} else {
		b3AddKey(set.far, key);
		store<i32>(row + ROW_FAR, load<i32>(row + ROW_FAR) + 1);
	}
}

export function b3RemovePair(set: b3PairSet, key: u64): void {
	if ((key & <u64>B3_CHILD_MASK) != 0) {
		b3RemoveKey(set.far, key);
		return;
	}

	let row = b3RowAt(set, b3GreaterShape(key));
	let partner = b3LesserPartner(key);
	let last = load<i32>(row + ROW_COUNT) - 1;
	for (let i = 0; i <= last; ++i) {
		if (load<u32>(row + <usize>i * 4) == partner) {
			store<u32>(row + <usize>i * 4, load<u32>(row + <usize>last * 4));
			store<u32>(row + <usize>last * 4, 0);
			store<i32>(row + ROW_COUNT, last);
			set.nearCount -= 1;
			return;
		}
	}
	if (b3RemoveKey(set.far, key)) {
		store<i32>(row + ROW_FAR, load<i32>(row + ROW_FAR) - 1);
	}
}
