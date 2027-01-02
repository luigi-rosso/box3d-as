// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT
// AnimaScript port of src/broad_phase.c

import { Parallel } from "rive/parallel";
import { B3_ASSERT, B3_ENABLE_VALIDATION, B3_NULL_INDEX } from "./core";
import { B3_MAX_TASKS, B3_SHAPE_POWER } from "./constants";
import { b3SpanBegin, b3SpanEnd, b3TraceRowAt, b3_traceTree } from "./trace";
import {
	b3AABB,
	b3AABB_Center,
	b3AABB_Extents,
	b3AABB_Overlaps,
	b3AbsMatrix3,
	b3Add,
	b3InvertTransform,
	b3MakeMatrixFromQuat,
	b3Matrix3,
	b3MaxInt,
	b3MinInt,
	b3MulMV,
	b3Pos_zero,
	b3Sub,
	b3ToRelativeTransform,
	b3Transform,
	b3TransformPoint,
	b3Vec3,
} from "./math_functions";
import { b3DynamicTree, b3DynamicTree_GetAABB, b3DynamicTree_GetUserData, b3TreeNode } from "./collision";
import {
	B3_LEAF_NODE,
	B3_MOVED_NODE,
	B3_NODE_INDEX_MASK,
	B3_ROOT_NODE,
	B3_TREE_STACK_SIZE,
	b3CreateTreeProxyInternal,
	b3DynamicTree_ClearMoved,
	b3DynamicTree_Create,
	b3DynamicTree_Destroy,
	b3DynamicTree_DestroyProxy,
	b3DynamicTree_MarkProxyMoved,
	b3DynamicTree_MarkProxyMovedSerial,
	b3DynamicTree_MoveProxyInternal,
	b3DynamicTree_FinishRebuild,
	b3DynamicTree_RebuildAt,
	b3DynamicTree_ReserveRebuild,
	b3DynamicTree_Validate,
	b3DynamicTree_ValidateNoMoved,
	b3GetLeftChild,
	b3HasTreeMoved,
	b3IsLeaf,
	b3NeedsRebuild,
} from "./dynamic_tree";
import { b3ContainsPair, b3ContainsShapePair, b3PairSet } from "./pair_set";
import { B3_CHILD_MASK, B3_SHAPE_MASK, b3ShapePairKey } from "./table";
import {
	b3BodyType,
	b3Capacity,
	b3ShapeId,
	b3_bodyTypeCount,
	b3_compoundShape,
	b3_dynamicBody,
	b3_kinematicBody,
	b3_staticBody,
} from "./types";
import { b3OverlapNodesAt, b3OverlapV, b3SetL } from "./simd";
import { Q_LOOP } from "./qsort";
import { b3Array_Resize } from "./container";
import { b3GetBodyTransform, b3ShouldBodiesCollide } from "./body";
import { b3CreateContact } from "./contact";
import { b3ParallelFor } from "./parallel_for";
import { b3World } from "./physics_world";
import { b3ShouldShapesCollide, b3_enableCustomFiltering } from "./shape";

// Store the proxy type in the lower 2 bits of the proxy key. This leaves 30 bits for the id.
@inline export function B3_PROXY_TYPE(key: i32): b3BodyType {
	return key & 3;
}

@inline export function B3_PROXY_ID(key: i32): i32 {
	return key >> 2;
}

@inline export function B3_PROXY_KEY(id: i32, type: b3BodyType): i32 {
	return (id << 2) | type;
}

const b3_emptySiblings = new StaticArray<i32>(0);

/// The broad-phase is used for computing pairs and performing volume queries and ray casts.
/// This broad-phase does not persist pairs. Instead, this reports potentially new pairs.
/// It is up to the client to consume the new pairs and to track subsequent overlap.
export class b3BroadPhase {
	// One tree for each body type.
	trees: StaticArray<b3DynamicTree> = new StaticArray<b3DynamicTree>(b3_bodyTypeCount);

	// The moved siblings gathered from the dynamic body tree.
	movedSiblings: StaticArray<i32> = b3_emptySiblings;

	// Tracks shape pairs that have a b3Contact
	// todo pairSet can grow quite large on the first time step and remain large
	pairSet: b3PairSet = new b3PairSet(0);

	// C's per step stack buffers, kept and grown across steps
	siblingBuffer: StaticArray<i32> = b3_emptySiblings;
	pairKeyBuffer: StaticArray<u64> = new StaticArray<u64>(0);
	pairContexts: Array<b3PairContext> = new Array<b3PairContext>();

	constructor() {
		for (let i = 0; i < b3_bodyTypeCount; ++i) {
			this.trees[i] = new b3DynamicTree();
		}
	}
}

@inline export function b3BroadPhase_MarkProxyMovedSerial(bp: b3BroadPhase, proxyKey: i32): void {
	let proxyType = B3_PROXY_TYPE(proxyKey);
	let proxyId = B3_PROXY_ID(proxyKey);
	b3DynamicTree_MarkProxyMovedSerial(bp.trees[proxyType], proxyId);
}

@inline export function b3BroadPhase_MarkProxyMoved(bp: b3BroadPhase, proxyKey: i32, aabb: b3AABB): void {
	let proxyType = B3_PROXY_TYPE(proxyKey);
	let proxyId = B3_PROXY_ID(proxyKey);
	b3DynamicTree_MarkProxyMoved(bp.trees[proxyType], proxyId, aabb);
}

// functions from broad_phase.c follow

export function b3CreateBroadPhase(bp: b3BroadPhase, capacity: b3Capacity): void {
	bp.pairSet = new b3PairSet(b3MaxInt(32, 2 * capacity.contactCount));

	let staticCapacity = b3MaxInt(16, capacity.staticShapeCount);
	bp.trees[b3_staticBody] = b3DynamicTree_Create(staticCapacity);

	let kinematicCapacity = 16;
	bp.trees[b3_kinematicBody] = b3DynamicTree_Create(kinematicCapacity);

	let dynamicCapacity = b3MaxInt(16, capacity.dynamicShapeCount);
	bp.trees[b3_dynamicBody] = b3DynamicTree_Create(dynamicCapacity);

	bp.movedSiblings = b3_emptySiblings;
}

export function b3DestroyBroadPhase(bp: b3BroadPhase): void {
	for (let i = 0; i < b3_bodyTypeCount; ++i) {
		b3DynamicTree_Destroy(bp.trees[i]);
	}

	// memset
	for (let i = 0; i < b3_bodyTypeCount; ++i) {
		bp.trees[i] = new b3DynamicTree();
	}
	bp.movedSiblings = b3_emptySiblings;
	bp.pairSet = new b3PairSet(0);
}

export function b3BroadPhase_CreateProxy(
	bp: b3BroadPhase,
	proxyType: b3BodyType,
	aabb: b3AABB,
	categoryBits: u64,
	shapeIndex: i32,
	forcePairCreation: bool,
): i32 {
	B3_ASSERT(0 <= proxyType && proxyType < b3_bodyTypeCount);

	let mark = proxyType != b3_staticBody || forcePairCreation;

	let proxyId = b3CreateTreeProxyInternal(bp.trees[proxyType], aabb, categoryBits, <u64>shapeIndex, mark);
	let proxyKey = B3_PROXY_KEY(proxyId, proxyType);
	return proxyKey;
}

export function b3BroadPhase_DestroyProxy(bp: b3BroadPhase, proxyKey: i32): void {
	let proxyType = B3_PROXY_TYPE(proxyKey);
	let proxyId = B3_PROXY_ID(proxyKey);

	B3_ASSERT(0 <= proxyType && proxyType < b3_bodyTypeCount);
	b3DynamicTree_DestroyProxy(bp.trees[proxyType], proxyId);
}

export function b3BroadPhase_MoveProxy(bp: b3BroadPhase, proxyKey: i32, aabb: b3AABB): void {
	let proxyType = B3_PROXY_TYPE(proxyKey);
	let proxyId = B3_PROXY_ID(proxyKey);

	let mark = true;
	b3DynamicTree_MoveProxyInternal(bp.trees[proxyType], proxyId, aabb, mark);
}

// Gather the sibling pairs with a moved node. This is done serially, it is cache friendly.
@unchecked
function b3GatherMovedSiblings(tree: b3DynamicTree, pairIndices: StaticArray<i32>): i32 {
	let nodes = changetype<usize>(tree.nodes);
	let nodeEnd = tree.nodeEnd;

	let count = 0;

	// Skip the root.
	for (let pair = 2; pair < nodeEnd; pair += 2) {
		// Keep it when either sibling moved.
		let node = b3NodeAt(nodes, pair);
		pairIndices[count] = pair;
		count += ((load<u32>(node + TN_FLAGINDEX) | load<u32>(node + sizeof<b3TreeNode>() + TN_FLAGINDEX)) & B3_MOVED_NODE) != 0 ? 1 : 0;
	}

	return count;
}

const B3_CANDIDATE_BATCH: i32 = 32;

struct b3CandidatePair {
	shapeIdA: i32 = 0;
	shapeIdB: i32 = 0;
}

// C keeps the flush buffers and the traversal stacks on the stack; here the per task context owns them.
class b3PairContext {
	world: b3World;
	pairKeys: Array<u64>;
	batch: StaticArray<b3CandidatePair> = new StaticArray<b3CandidatePair>(B3_CANDIDATE_BATCH);
	batchCount: i32 = 0;

	// Compound shapes are static only, so only the static cross pass can meet one. Elsewhere
	// this stays false and the batch never reads a shape type.
	checkCompounds: bool = false;

	plain: StaticArray<b3CandidatePair> = new StaticArray<b3CandidatePair>(B3_CANDIDATE_BATCH);
	candidates: StaticArray<b3CandidatePair> = new StaticArray<b3CandidatePair>(B3_CANDIDATE_BATCH);
	proxyStack: StaticArray<usize> = new StaticArray<usize>(B3_TREE_STACK_SIZE);
	pairStack: StaticArray<b3AddressPair> = new StaticArray<b3AddressPair>(B3_TREE_STACK_SIZE);

	// A parallel part's new pair keys, which it cannot push; overflow when they outgrow the buffer
	parallelKeys: StaticArray<u64> = new StaticArray<u64>(0);
	parallelKeyCount: i32 = 0;
	overflow: bool = false;

	compoundStack: StaticArray<usize> = new StaticArray<usize>(B3_TREE_STACK_SIZE);

	// The inverse transform of the last compound met, and what it does to a box's extents
	frameShapeId: i32 = B3_NULL_INDEX;
	frame: b3Transform = b3Transform();
	frameExtents: b3Matrix3 = b3Matrix3();

	constructor(world: b3World, pairKeys: Array<u64>) {
		this.world = world;
		this.pairKeys = pairKeys;
	}
}

struct b3NodePair {
	a: b3TreeNode = b3TreeNode();
	b: b3TreeNode = b3TreeNode();

	constructor(a: b3TreeNode, b: b3TreeNode) {
		this.a = a;
		this.b = b;
	}
}

struct b3AddressPair {
	a: usize = 0;
	b: usize = 0;

	constructor(a: usize, b: usize) {
		this.a = a;
		this.b = b;
	}
}

// b3PrefetchHash is a cache hint only and is not ported.

// The shape pair gauntlet. Everything here is a property of the pair, not of a compound child,
// so a compound runs it once for the whole pair.
function b3ShouldCreatePair(world: b3World, shapeIdA: i32, shapeIdB: i32): bool {
	let shapeA = world.shapes[shapeIdA];
	let shapeB = world.shapes[shapeIdB];

	let bodyIdA = shapeA.bodyId;
	let bodyIdB = shapeB.bodyId;

	// Are the shapes on the same body?
	if (bodyIdA == bodyIdB) {
		return false;
	}

	// Sensors are handled elsewhere
	if (shapeA.sensorIndex != B3_NULL_INDEX || shapeB.sensorIndex != B3_NULL_INDEX) {
		return false;
	}

	if (b3ShouldShapesCollide(shapeA.filter, shapeB.filter) == false) {
		return false;
	}

	// Does a joint override collision?
	if (b3ShouldBodiesCollide(world, bodyIdA, bodyIdB) == false) {
		return false;
	}

	// Custom user filter; parallel parts run only without one
	if (!Parallel.inPart()) {
		if ((shapeA.flags & b3_enableCustomFiltering) != 0 || (shapeB.flags & b3_enableCustomFiltering) != 0) {
			let customFilterFcn = world.customFilterFcn;
			if (customFilterFcn != null) {
				let idA = b3ShapeId();
				idA.index1 = shapeIdA + 1;
				idA.world0 = world.worldId;
				idA.generation = shapeA.generation;
				let idB = b3ShapeId();
				idB.index1 = shapeIdB + 1;
				idB.world0 = world.worldId;
				idB.generation = shapeB.generation;
				if (customFilterFcn(idA, idB) == false) {
					return false;
				}
			}
		}
	}

	return true;
}

@inline function b3AddPairKey(context: b3PairContext, key: u64): void {
	if (!Parallel.inPart()) {
		context.pairKeys.push(key);
	} else if (context.parallelKeyCount < context.parallelKeys.length) {
		context.parallelKeys[context.parallelKeyCount] = key;
		context.parallelKeyCount += 1;
	} else {
		context.overflow = true;
	}
}

// One of the two shapes is a compound, so the pair becomes one pair per overlapping child. The
// child boxes live in the compound frame, so the other shape's box has to be demoted and pulled
// into that frame first.
function b3EmitCompoundPairs(context: b3PairContext, compoundShapeId: i32, otherShapeId: i32): void {
	let world = context.world;

	let compoundShape = world.shapes[compoundShapeId];
	let otherShape = world.shapes[otherShapeId];

	let otherProxyKey = otherShape.proxyKey;
	B3_ASSERT(otherProxyKey != B3_NULL_INDEX);
	let otherAABB = b3DynamicTree_GetAABB(world.broadPhase.trees[B3_PROXY_TYPE(otherProxyKey)], B3_PROXY_ID(otherProxyKey));

	// Neighboring candidates mostly share a compound, and no body moves while pairs are gathered
	if (context.frameShapeId != compoundShapeId) {
		// Query bounds are float world space, so the demoted transform is the matching float frame
		let frame = b3InvertTransform(b3ToRelativeTransform(b3GetBodyTransform(world, compoundShape.bodyId), b3Pos_zero));
		context.frame = frame;
		context.frameExtents = b3AbsMatrix3(b3MakeMatrixFromQuat(frame.q));
		context.frameShapeId = compoundShapeId;
	}

	// b3AABB_Transform
	let center = b3TransformPoint(context.frame, b3AABB_Center(otherAABB));
	let extent = b3MulMV(context.frameExtents, b3AABB_Extents(otherAABB));

	let startCount = Parallel.inPart() ? context.parallelKeyCount : context.pairKeys.length;
	let lower = b3Sub(center, extent);
	let upper = b3Add(center, extent);
	let nodes = changetype<usize>(compoundShape.compound!.nodes);
	let shapesKey = b3ShapePairKey(compoundShapeId, otherShapeId, 0);
	if (ASC_FEATURE_SIMD) {
		b3QueryCompoundPairs<v128>(context, nodes, lower, upper, shapesKey);
	} else {
		b3QueryCompoundPairs<f32>(context, nodes, lower, upper, shapesKey);
	}

	if (Parallel.inPart()) {
		if (context.parallelKeyCount > startCount && b3ShouldCreatePair(world, compoundShapeId, otherShapeId) == false) {
			context.parallelKeyCount = startCount;
		}
	} else if (context.pairKeys.length > startCount && b3ShouldCreatePair(world, compoundShapeId, otherShapeId) == false) {
		b3Array_Resize(context.pairKeys, startCount);
	}
}

// Each vector starts or ends with a lane that always passes, next to the node's x, y and z
@inline function b3BoxOverlapsNodeL<T>(boxLower: T, boxUpper: T, lower: b3Vec3, upper: b3Vec3, node: usize): bool {
	if (isFloat<T>()) {
		return lower.x <= load<f32>(node + 12) &&
			lower.y <= load<f32>(node + 16) &&
			lower.z <= load<f32>(node + 20) &&
			load<f32>(node) <= upper.x &&
			load<f32>(node + 4) <= upper.y &&
			load<f32>(node + 8) <= upper.z;
	} else {
		return i32x4.all_true(v128.and(f32x4.le(boxLower, v128.load(node + 8)), f32x4.le(v128.load(node), boxUpper)));
	}
}

// C's b3TreeView_Query with b3CompoundChildCallback, for a box in the compound's frame. Child 0's key is the shapes' own.
@unchecked
function b3QueryCompoundPairs<T>(context: b3PairContext, nodes: usize, lower: b3Vec3, upper: b3Vec3, shapesKey: u64): void {
	let rootFlags = load<u32>(b3NodeAt(nodes, B3_ROOT_NODE) + TN_FLAGINDEX);
	let pairSet = context.world.broadPhase.pairSet;
	let stack = context.compoundStack;
	let stackCount = 0;
	let boxLower = b3SetL<T>(-Infinity, lower.x, lower.y, lower.z);
	let boxUpper = b3SetL<T>(upper.x, upper.y, upper.z, Infinity);
	let pair = (rootFlags & B3_LEAF_NODE) != 0 ? b3NodeAt(nodes, B3_ROOT_NODE) : b3ChildPairAt(nodes, rootFlags);

	while (true) {
		for (let node = pair; node <= <usize>(pair + sizeof<b3TreeNode>()); node = <usize>(node + sizeof<b3TreeNode>())) {
			if (b3BoxOverlapsNodeL<T>(boxLower, boxUpper, lower, upper, node) == false) {
				continue;
			}

			let flags = load<u32>(node + TN_FLAGINDEX);
			if ((flags & B3_LEAF_NODE) != 0) {
				let key = shapesKey | <u64>(load<i32>(node + TN_SHAPEINDEX) & B3_CHILD_MASK);
				if (b3ContainsPair(pairSet, key) == false) {
					b3AddPairKey(context, key);
				}
			} else if (stackCount < B3_TREE_STACK_SIZE) {
				stack[stackCount++] = b3ChildPairAt(nodes, flags);
			} else {
				B3_ASSERT(stackCount < B3_TREE_STACK_SIZE);
			}
		}

		if (stackCount == 0) {
			return;
		}
		pair = stack[--stackCount];
	}
}

function b3FlushCandidatePairs(context: b3PairContext): void {
	let world = context.world;
	let bp = world.broadPhase;

	let count1 = context.batchCount;
	context.batchCount = 0;

	let plain = context.plain;
	let plainCount = 0;

	if (context.checkCompounds) {
		// A compound expands into one pair per child, so its key is not known yet and it cannot
		// ride the batched cull below.
		let shapes = world.shapes;
		for (let i = 0; i < count1; ++i) {
			let candidate = context.batch[i];
			let compoundA = shapes[candidate.shapeIdA].type == b3_compoundShape;
			let compoundB = shapes[candidate.shapeIdB].type == b3_compoundShape;

			if (compoundA) {
				// Compound versus compound is not supported
				B3_ASSERT(compoundB == false);
				b3EmitCompoundPairs(context, candidate.shapeIdA, candidate.shapeIdB);
			} else if (compoundB) {
				b3EmitCompoundPairs(context, candidate.shapeIdB, candidate.shapeIdA);
			} else {
				plain[plainCount] = candidate;
				plainCount += 1;
			}
		}
	} else {
		for (let i = 0; i < count1; ++i) {
			plain[i] = context.batch[i];
		}
		plainCount = count1;
	}

	// Cull existing pairs.
	let candidates = context.candidates;
	let count2 = 0;
	for (let i = 0; i < plainCount; ++i) {
		if (!context.checkCompounds || b3ContainsShapePair(bp.pairSet, plain[i].shapeIdA, plain[i].shapeIdB) == false) {
			candidates[count2] = plain[i];
			count2 += 1;
		}
	}

	// Filter candidates.
	for (let i = 0; i < count2; ++i) {
		if (b3ShouldCreatePair(world, candidates[i].shapeIdA, candidates[i].shapeIdB)) {
			// The pair passed the gauntlet. A new contact will be created.
			let key = b3ShapePairKey(candidates[i].shapeIdA, candidates[i].shapeIdB, 0);
			b3AddPairKey(context, key);
		}
	}
}

@inline function b3AddCandidatePair(shapeIdA: i32, shapeIdB: i32, context: b3PairContext): void {
	// Follow shape index order.
	let lesser = b3MinInt(shapeIdA, shapeIdB);
	let greater = b3MaxInt(shapeIdA, shapeIdB);

	// Most pairs exist. Where compounds are possible every candidate rides in the batch, whose bounds order the filter calls.
	if (!context.checkCompounds && b3ContainsShapePair(context.world.broadPhase.pairSet, lesser, greater)) {
		return;
	}

	ref candidate = context.batch[context.batchCount];
	candidate.shapeIdA = lesser;
	candidate.shapeIdB = greater;
	context.batchCount += 1;
	if (context.batchCount == B3_CANDIDATE_BATCH) {
		b3FlushCandidatePairs(context);
	}
}

const TN_FLAGINDEX = offsetof<b3TreeNode>("flagIndex");
const TN_SHAPEINDEX = offsetof<b3TreeNode>("heightOrShapeIndex");

@inline function b3NodeAt(nodes: usize, index: i32): usize {
	return nodes + <usize>index * sizeof<b3TreeNode>();
}

@inline function b3ChildPairAt(nodes: usize, flags: u32): usize {
	return b3NodeAt(nodes, <i32>(flags & B3_NODE_INDEX_MASK));
}

// Did either move and if so do they overlap?
@inline function b3TestPairAt(a: usize, b: usize): bool {
	return ((load<u32>(a + TN_FLAGINDEX) | load<u32>(b + TN_FLAGINDEX)) & B3_MOVED_NODE) != 0 && b3OverlapNodesAt(a, b);
}

@inline function b3TestPair(a: b3TreeNode, b: b3TreeNode): bool {
	return ((a.flagIndex | b.flagIndex) & B3_MOVED_NODE) != 0 && b3OverlapV(a.aabb, b.aabb);
}

// Nodes are addresses, which hold while pairs are gathered
function b3CollideProxyAndSubtree(proxy: usize, nodes: usize, pair: usize, context: b3PairContext): void {
	let proxyMark = load<u32>(proxy + TN_FLAGINDEX) & B3_MOVED_NODE;
	let shapeId = load<i32>(proxy + TN_SHAPEINDEX);

	let stack = context.proxyStack;
	let stackCount = 0;
	stack[stackCount++] = pair;

	while (stackCount > 0) {
		pair = stack[--stackCount];
		for (let i = 0; i < 2; ++i) {
			let node = b3NodeAt(pair, i);
			let flags = load<u32>(node + TN_FLAGINDEX);
			if (((flags | proxyMark) & B3_MOVED_NODE) == 0) {
				continue;
			}

			if (b3OverlapNodesAt(proxy, node) == false) {
				continue;
			}

			if ((flags & B3_LEAF_NODE) != 0) {
				b3AddCandidatePair(shapeId, load<i32>(node + TN_SHAPEINDEX), context);
			} else {
				if (stackCount < B3_TREE_STACK_SIZE) {
					stack[stackCount++] = b3ChildPairAt(nodes, flags);
				} else {
					B3_ASSERT(stackCount < B3_TREE_STACK_SIZE);
				}
			}
		}
	}
}

// Helper for b3CollideCrossPairs to avoid code duplication. Returns the new stack count, which C
// writes through a pointer.
@inline function b3VisitPair(
	arrayA: usize,
	arrayB: usize,
	nodeA: usize,
	nodeB: usize,
	stack: StaticArray<b3AddressPair>,
	stackCount: i32,
	context: b3PairContext,
): i32 {
	if (b3TestPairAt(nodeA, nodeB) == false) {
		return stackCount;
	}

	let flagsA = load<u32>(nodeA + TN_FLAGINDEX);
	let flagsB = load<u32>(nodeB + TN_FLAGINDEX);
	let leafA = (flagsA & B3_LEAF_NODE) != 0;
	let leafB = (flagsB & B3_LEAF_NODE) != 0;
	if (leafA && leafB) {
		b3AddCandidatePair(load<i32>(nodeA + TN_SHAPEINDEX), load<i32>(nodeB + TN_SHAPEINDEX), context);
	} else if (leafA) {
		b3CollideProxyAndSubtree(nodeA, arrayB, b3ChildPairAt(arrayB, flagsB), context);
	} else if (leafB) {
		b3CollideProxyAndSubtree(nodeB, arrayA, b3ChildPairAt(arrayA, flagsA), context);
	} else {
		if (stackCount < B3_TREE_STACK_SIZE) {
			stack[stackCount] = b3AddressPair(b3ChildPairAt(arrayA, flagsA), b3ChildPairAt(arrayB, flagsB));
			stackCount += 1;
		} else {
			B3_ASSERT(stackCount < B3_TREE_STACK_SIZE);
		}
	}

	return stackCount;
}

// This collides two sub-trees against each other. They can live in the same dynamic tree.
// This can only generate pairs cross sub-tree, but not within a sub-tree. This fact means
// this does not generate duplicate pairs.
// For example consider the full binary tree A (B (D  E) C (F G))
// Colliding children of A (B and C) can give pairs (D,F) (D,G) (E,F) and (E,G).
// Then colliding children of B can give the pair (D,E) and for C (F,G).
// So no duplicates even when used for self-collision.
// Whenever a proxy is moved, the flag is propagated up the hierarchy to the root. So
// self collision gathers all those moved internal nodes and collides their subtrees together.
// See Real-time collision detection section 6.3.2. This is faster than querying every moved
// proxy against the whole tree. Scaling is linear instead of linear * log.
// Many other physics engines do this (Bepu, Rapier, etc). So nothing new here.
function b3CollideCrossPairs(
	arrayA: usize,
	arrayB: usize,
	subtreeA: usize,
	subtreeB: usize,
	context: b3PairContext,
): void {
	let stack = context.pairStack;
	let stackCount = 0;

	// Seed the stack.
	stackCount = b3VisitPair(arrayA, arrayB, subtreeA, subtreeB, stack, stackCount, context);

	while (stackCount > 0) {
		let pair = stack[--stackCount];
		for (let i = 0; i < 2; ++i) {
			for (let j = 0; j < 2; ++j) {
				stackCount = b3VisitPair(arrayA, arrayB, b3NodeAt(pair.a, i), b3NodeAt(pair.b, j), stack, stackCount, context);
			}
		}
	}
}

// This takes moved internal nodes and collides their sub-trees against each other.
// One pair context per worker, reset for each task
// A parallel part's context, which b3PrepareParallelPairs made, already points at the world
function b3AcquirePairContext(world: b3World, workerIndex: i32): b3PairContext {
	let contexts = world.broadPhase.pairContexts;
	if (Parallel.inPart()) {
		let context = contexts[workerIndex];
		context.batchCount = 0;
		context.checkCompounds = false;
		context.frameShapeId = B3_NULL_INDEX;
		return context;
	}

	while (contexts.length <= workerIndex) {
		contexts.push(new b3PairContext(world, world.taskContexts[contexts.length].pairKeys));
	}

	let context = contexts[workerIndex];
	context.world = world;
	context.pairKeys = world.taskContexts[workerIndex].pairKeys;
	context.batchCount = 0;
	context.checkCompounds = false;
	context.frameShapeId = B3_NULL_INDEX;
	return context;
}

export function b3SelfPairsTask(startIndex: i32, endIndex: i32, workerIndex: i32, world: b3World): void {
	let bp = world.broadPhase;
	let tree = bp.trees[b3_dynamicBody];
	let nodes = changetype<usize>(tree.nodes);
	let siblingIndices = bp.movedSiblings;

	let pairContext = b3AcquirePairContext(world, workerIndex);

	for (let i = startIndex; i < endIndex; ++i) {
		let nodeIndex = siblingIndices[i];
		b3CollideCrossPairs(nodes, nodes, b3NodeAt(nodes, nodeIndex), b3NodeAt(nodes, nodeIndex + 1), pairContext);
	}

	b3FlushCandidatePairs(pairContext);
}

const B3_CROSS_SEED_COUNT: i32 = 64;

// C's stack buffers for the cross seeds and their search queue
const s_crossQueue = new StaticArray<b3NodePair>(2 * B3_CROSS_SEED_COUNT);
const s_crossSeeds = new StaticArray<b3NodePair>(2 * B3_CROSS_SEED_COUNT);

// This does a serial cross-tree breadth first search until the queue is full. Then it returns
// the queue pairs as seeds for a parallel search. C's seeds pointer is seeds plus seedBase.
function b3GatherCrossSeeds(
	treeA: b3DynamicTree,
	treeB: b3DynamicTree,
	seeds: StaticArray<b3NodePair>,
	seedBase: i32,
): i32 {
	let nodesA = treeA.nodes;
	let nodesB = treeB.nodes;

	// Breadth-first search from the two roots as one pair. An empty tree has a sentinel root that
	// survives nothing.
	let queue = s_crossQueue;
	let mask = 2 * B3_CROSS_SEED_COUNT - 1;
	let head = 0;
	let tail = 0;

	let rootA = nodesA[B3_ROOT_NODE];
	let rootB = nodesB[B3_ROOT_NODE];
	if (b3TestPair(rootA, rootB)) {
		queue[tail & mask] = b3NodePair(rootA, rootB);
		tail += 1;
	}

	let seedCount = 0;
	while (head < tail && seedCount + (tail - head) + 3 < B3_CROSS_SEED_COUNT) {
		let pair = queue[head & mask];
		head += 1;

		if (b3IsLeaf(pair.a) || b3IsLeaf(pair.b)) {
			seeds[seedBase + seedCount++] = pair;
			continue;
		}

		let a = b3GetLeftChild(pair.a);
		let b = b3GetLeftChild(pair.b);

		// Nodes have two children each, so four combinations.
		for (let i = 0; i < 2; ++i) {
			for (let j = 0; j < 2; ++j) {
				if (b3TestPair(nodesA[a + i], nodesB[b + j])) {
					queue[tail & mask] = b3NodePair(nodesA[a + i], nodesB[b + j]);
					tail += 1;
				}
			}
		}
	}

	while (head < tail) {
		seeds[seedBase + seedCount] = queue[head & mask];
		seedCount += 1;
		head += 1;
	}

	return seedCount;
}

export class b3CrossContext {
	world: b3World;
	seeds: StaticArray<b3NodePair>;
	staticSeedCount: i32;
	checkCompounds: bool;

	constructor(world: b3World, seeds: StaticArray<b3NodePair>, staticSeedCount: i32, checkCompounds: bool) {
		this.world = world;
		this.seeds = seeds;
		this.staticSeedCount = staticSeedCount;
		this.checkCompounds = checkCompounds;
	}
}

export function b3CrossPairsTask(startIndex: i32, endIndex: i32, workerIndex: i32, crossContext: b3CrossContext): void {
	let world = crossContext.world;
	let bp = world.broadPhase;
	let staticNodes = changetype<usize>(bp.trees[b3_staticBody].nodes);
	let kinematicNodes = changetype<usize>(bp.trees[b3_kinematicBody].nodes);
	let dynamicNodes = changetype<usize>(bp.trees[b3_dynamicBody].nodes);
	let seeds = changetype<usize>(crossContext.seeds);

	let pairContext = b3AcquirePairContext(world, workerIndex);

	// Static seeds come first, so the two passes are contiguous sub-ranges. The batch is drained
	// between them because only the static pass can meet a compound.
	let staticEnd = b3MinInt(endIndex, crossContext.staticSeedCount);

	pairContext.checkCompounds = crossContext.checkCompounds;
	for (let i = startIndex; i < staticEnd; ++i) {
		let seed = seeds + <usize>i * sizeof<b3NodePair>();
		b3CollideCrossPairs(dynamicNodes, staticNodes, seed + offsetof<b3NodePair>("a"), seed + offsetof<b3NodePair>("b"), pairContext);
	}
	b3FlushCandidatePairs(pairContext);

	pairContext.checkCompounds = false;
	for (let i = b3MaxInt(startIndex, crossContext.staticSeedCount); i < endIndex; ++i) {
		let seed = seeds + <usize>i * sizeof<b3NodePair>();
		b3CollideCrossPairs(dynamicNodes, kinematicNodes, seed + offsetof<b3NodePair>("a"), seed + offsetof<b3NodePair>("b"), pairContext);
	}
	b3FlushCandidatePairs(pairContext);
}

function b3UpdateTreesTask(world: b3World): void {
	let trace = b3TraceRowAt(0);
	let traceBegin = b3SpanBegin(trace);
	b3UpdateTreesTaskAt(world);
	b3SpanEnd(trace, b3_traceTree, traceBegin);
}

// b3UpdateTreesTask in a parallel part, between b3ReserveTreesTask and b3FinishTreesTask
export function b3UpdateTreesTaskAt(world: b3World): void {
	b3DynamicTree_RebuildAt(world.broadPhase.trees[b3_dynamicBody], false);
	b3DynamicTree_RebuildAt(world.broadPhase.trees[b3_kinematicBody], false);
}

export function b3ReserveTreesTask(world: b3World): void {
	b3DynamicTree_ReserveRebuild(world.broadPhase.trees[b3_dynamicBody]);
	b3DynamicTree_ReserveRebuild(world.broadPhase.trees[b3_kinematicBody]);
}

export function b3FinishTreesTask(world: b3World): void {
	b3DynamicTree_FinishRebuild(world.broadPhase.trees[b3_dynamicBody], false);
	b3DynamicTree_FinishRebuild(world.broadPhase.trees[b3_kinematicBody], false);
}

// Task that can be done in parallel with the narrow-phase
// - rebuild the collision tree for dynamic and kinematic bodies to keep their query performance good
// The closure carries the world, so the task context argument is unused. A null task is 0.
function b3EnqueueTreeUpdate(world: b3World): void {
	if (world.taskCount < B3_MAX_TASKS) {
		world.userTreeTask = world.enqueueTaskFcn(
			(taskContext: u64): void => b3UpdateTreesTask(world),
			0,
			world.userTaskContext,
			"rebuild tree",
		);
		world.taskCount += 1;
		world.activeTaskCount += world.userTreeTask == 0 ? 0 : 1;
	} else {
		world.userTreeTask = 0;
		b3UpdateTreesTask(world);
	}
}

class b3PairKeySorter {
	pairKeys: StaticArray<u64> = new StaticArray<u64>(0);

	@inline less(i: i32, j: i32): bool {
		return this.pairKeys[i] < this.pairKeys[j];
	}

	@inline swap(i: i32, j: i32): void {
		let tmp_ = this.pairKeys[i];
		this.pairKeys[i] = this.pairKeys[j];
		this.pairKeys[j] = tmp_;
	}
}

const s_pairKeySorter = new b3PairKeySorter();

// Finds a step's new pairs somewhere else, such as on parallel calls, or answers false to leave it here
export type b3LanePairsFcn = (world: b3World, crossContext: b3CrossContext, crossCount: i32, selfCount: i32) => bool;

let b3_lanePairs: b3LanePairsFcn? = null;

export function b3SetLanePairs(fcn: b3LanePairsFcn?): void {
	b3_lanePairs = fcn;
}

// Gives every worker a pair context pointing at the world, with room for keyCapacity new pairs
export function b3PrepareParallelPairs(world: b3World, keyCapacity: i32): void {
	let contexts = world.broadPhase.pairContexts;
	while (contexts.length < world.workerCount) {
		contexts.push(new b3PairContext(world, world.taskContexts[contexts.length].pairKeys));
	}

	for (let i = 0; i < world.workerCount; ++i) {
		let context = contexts[i];
		context.world = world;
		context.pairKeys = world.taskContexts[i].pairKeys;
		if (context.parallelKeys.length < keyCapacity) {
			context.parallelKeys = new StaticArray<u64>(keyCapacity);
		}
		context.parallelKeyCount = 0;
		context.overflow = false;
	}
}

// Moves the parts' new pairs into the task contexts and answers how many, or -1 when a part ran out of room
export function b3CollectParallelPairs(world: b3World): i32 {
	let contexts = world.broadPhase.pairContexts;
	let total = 0;
	for (let i = 0; i < world.workerCount; ++i) {
		if (contexts[i].overflow) {
			return -1;
		}
		total += contexts[i].parallelKeyCount;
	}

	for (let i = 0; i < world.workerCount; ++i) {
		let context = contexts[i];
		let pairKeys = world.taskContexts[i].pairKeys;
		let keys = context.parallelKeys;
		for (let k = 0; k < context.parallelKeyCount; ++k) {
			pairKeys.push(keys[k]);
		}
	}
	return total;
}

export function b3UpdateBroadPhasePairs(world: b3World): void {
	let bp = world.broadPhase;

	let needUpdate = b3HasTreeMoved(bp.trees[b3_staticBody]);
	needUpdate = needUpdate || b3NeedsRebuild(bp.trees[b3_kinematicBody]);
	needUpdate = needUpdate || b3NeedsRebuild(bp.trees[b3_dynamicBody]);

	if (needUpdate == false) {
		return;
	}

	for (let i = 0; i < world.workerCount; ++i) {
		world.taskContexts[i].pairKeys.length = 0;
	}

	// Generate pairs by querying the dynamic body tree against itself and against
	// the kinematic and static trees.
	{
		// Get the sibling pairs of the dynamic body tree that have moved.
		let dynamicTree = bp.trees[b3_dynamicBody];
		let pairCapacity = b3MaxInt(dynamicTree.nodeEnd / 2, 1);
		if (bp.siblingBuffer.length < pairCapacity) {
			bp.siblingBuffer = new StaticArray<i32>(b3MaxInt(pairCapacity, 2 * bp.siblingBuffer.length));
		}
		bp.movedSiblings = bp.siblingBuffer;
		let dynamicMoveCount = b3GatherMovedSiblings(dynamicTree, bp.movedSiblings);

		// Get seeds for colliding against the static and kinematic trees.
		let crossSeeds = s_crossSeeds;
		let staticSeedCount = b3GatherCrossSeeds(dynamicTree, bp.trees[b3_staticBody], crossSeeds, 0);
		B3_ASSERT(staticSeedCount <= B3_CROSS_SEED_COUNT);
		let kinematicSeedCount = b3GatherCrossSeeds(dynamicTree, bp.trees[b3_kinematicBody], crossSeeds, staticSeedCount);
		B3_ASSERT(kinematicSeedCount <= B3_CROSS_SEED_COUNT);
		let crossMoveCount = staticSeedCount + kinematicSeedCount;

		// Collide the dynamic body tree against the static and kinematic trees.
		let crossContext = new b3CrossContext(world, crossSeeds, staticSeedCount, world.compoundShapeCount > 0);
		let lanePairs = b3_lanePairs;
		if (lanePairs == null || lanePairs(world, crossContext, crossMoveCount, dynamicMoveCount) == false) {
			b3ParallelFor(
				world,
				(startIndex: i32, endIndex: i32, workerIndex: i32): void =>
					b3CrossPairsTask(startIndex, endIndex, workerIndex, crossContext),
				crossMoveCount,
				1,
				"cross pairs",
			);

			// Collide the dynamic body tree against itself.
			b3ParallelFor(
				world,
				(startIndex: i32, endIndex: i32, workerIndex: i32): void => b3SelfPairsTask(startIndex, endIndex, workerIndex, world),
				dynamicMoveCount,
				64,
				"self pairs",
			);
		}
	}

	b3DynamicTree_ClearMoved(bp.trees[b3_staticBody]);

	// Update stale trees.
	b3EnqueueTreeUpdate(world);

	// Pairs arrive in deterministic order but scrambled relative to body and shape order.
	// Sorting them here improves solver performance and makes contact order independent of
	// tree structure.
	let pairCount = 0;
	for (let i = 0; i < world.workerCount; ++i) {
		pairCount += world.taskContexts[i].pairKeys.length;
	}

	if (bp.pairKeyBuffer.length < pairCount) {
		bp.pairKeyBuffer = new StaticArray<u64>(b3MaxInt(pairCount, 2 * bp.pairKeyBuffer.length));
	}
	let pairKeys = bp.pairKeyBuffer;
	let keyCount = 0;
	for (let i = 0; i < world.workerCount; ++i) {
		let workerKeys = world.taskContexts[i].pairKeys;
		let workerCount = workerKeys.length;
		for (let k = 0; k < workerCount; ++k) {
			pairKeys[keyCount + k] = workerKeys[k];
		}
		keyCount += workerCount;
	}

	B3_ASSERT(keyCount == pairCount);

	if (pairCount > 1) {
		s_pairKeySorter.pairKeys = pairKeys;
		Q_LOOP<b3PairKeySorter>(pairCount, s_pairKeySorter);
	}

	for (let i = 0; i < keyCount; ++i) {
		let key = pairKeys[i];

		// The traversal is cross subtree and the seeds are disjoint, so a duplicate key means a
		// real bug. Trap it in a validation build, and skip rather than double add to the pair
		// set, which a later destroy would then remove once.
		let duplicate = i > 0 && key == pairKeys[i - 1];
		if (duplicate) {
			continue;
		}

		let shapeIdA = <i32>((key >> <u64>(64 - B3_SHAPE_POWER)) & <u64>B3_SHAPE_MASK);
		let shapeIdB = <i32>((key >> <u64>(64 - 2 * B3_SHAPE_POWER)) & <u64>B3_SHAPE_MASK);
		let childIndex = <i32>(key & <u64>B3_CHILD_MASK);

		let shapeA = world.shapes[shapeIdA];
		let shapeB = world.shapes[shapeIdB];

		b3CreateContact(world, shapeA, shapeB, childIndex);
	}

	bp.movedSiblings = b3_emptySiblings;
}

export function b3BroadPhase_TestOverlap(bp: b3BroadPhase, proxyKeyA: i32, proxyKeyB: i32): bool {
	let typeIndexA = B3_PROXY_TYPE(proxyKeyA);
	let proxyIdA = B3_PROXY_ID(proxyKeyA);
	let typeIndexB = B3_PROXY_TYPE(proxyKeyB);
	let proxyIdB = B3_PROXY_ID(proxyKeyB);

	let aabbA = b3DynamicTree_GetAABB(bp.trees[typeIndexA], proxyIdA);
	let aabbB = b3DynamicTree_GetAABB(bp.trees[typeIndexB], proxyIdB);
	return b3AABB_Overlaps(aabbA, aabbB);
}

export function b3BroadPhase_GetShapeIndex(bp: b3BroadPhase, proxyKey: i32): i32 {
	let typeIndex = B3_PROXY_TYPE(proxyKey);
	let proxyId = B3_PROXY_ID(proxyKey);

	return <i32>b3DynamicTree_GetUserData(bp.trees[typeIndex], proxyId);
}

export function b3ValidateBroadPhase(bp: b3BroadPhase): void {
	b3DynamicTree_Validate(bp.trees[b3_dynamicBody]);
	b3DynamicTree_Validate(bp.trees[b3_kinematicBody]);

	// todo validate every shape AABB is contained in tree AABB
}

export function b3ValidateNoMoved(bp: b3BroadPhase): void {
	if (B3_ENABLE_VALIDATION) {
		for (let j = 0; j < b3_bodyTypeCount; ++j) {
			let tree = bp.trees[j];
			b3DynamicTree_ValidateNoMoved(tree);
		}
	}
}
