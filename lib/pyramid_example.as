// SPDX-License-Identifier: MIT
// The README's example: a ball thrown at a pyramid of boxes, drawn as flat shaded 2D paths.

import { Layout } from "rive/host";
import { Path } from "rive/path";
import { Paint } from "rive/paint";
import { Renderer } from "rive/renderer";
import { Color } from "rive/color";
import { Vector } from "rive/vector";
import {
	b3Body_GetPosition,
	b3Body_GetRotation,
	b3Body_SetLinearVelocity,
	b3BodyId,
	b3CreateBody,
	b3CreateHullShape,
	b3CreateSphereShape,
	b3CreateWorld,
	b3DefaultBodyDef,
	b3DefaultShapeDef,
	b3DefaultWorldDef,
	b3DestroyWorld,
	b3MakeBoxHull,
	b3RotateVector,
	b3Sphere,
	b3Vec3,
	b3World_Step,
	b3WorldId,
	b3_dynamicBody,
} from "./box3d";

const STEP: f32 = <f32>(1.0 / 60.0);
const ROWS: i32 = 5;
const BOXES: i32 = 15;
const HALF: f32 = 0.5;
const RADIUS: f32 = 0.7;
const GROUND: f32 = 7.0;
const THROW_AT: i32 = 60;
const RESTART_AT: i32 = 420;

// The camera looks from the right and above, with no perspective.
const YAW: f32 = 0.6;
const PITCH: f32 = 0.42;

export class PyramidExample extends Layout {
	worldId: b3WorldId = b3CreateWorld(b3DefaultWorldDef());
	boxes: Array<b3BodyId> = [];
	ball: b3BodyId = this.makeWorld();
	steps: i32 = 0;
	time: f32 = 0;

	width: f32 = 640;
	height: f32 = 360;
	right: b3Vec3 = b3Vec3(Mathf.cos(YAW), 0.0, -Mathf.sin(YAW));
	up: b3Vec3 = b3Vec3(-Mathf.sin(YAW) * Mathf.sin(PITCH), Mathf.cos(PITCH), -Mathf.cos(YAW) * Mathf.sin(PITCH));
	toCamera: b3Vec3 = b3Vec3(Mathf.sin(YAW) * Mathf.cos(PITCH), Mathf.sin(PITCH), Mathf.cos(YAW) * Mathf.cos(PITCH));

	paths: Array<Path> = [];
	paints: Array<Paint> = [];
	used: i32 = 0;

	private makeWorld(): b3BodyId {
		let groundDef = b3DefaultBodyDef();
		groundDef.position = b3Vec3(0.0, -1.0, 0.0);
		let ground = b3CreateBody(this.worldId, groundDef);
		b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(GROUND, 1.0, GROUND).base);

		let box = b3MakeBoxHull(HALF, HALF, HALF);
		this.boxes = [];
		for (let row = 0; row < ROWS; ++row) {
			for (let i = 0; i < ROWS - row; ++i) {
				let def = b3DefaultBodyDef();
				def.type = b3_dynamicBody;
				let x: f32 = (<f32>i - <f32>(ROWS - row - 1) * <f32>0.5) * <f32>1.1;
				def.position = b3Vec3(x, HALF + <f32>row, 0.0);
				let body = b3CreateBody(this.worldId, def);
				b3CreateHullShape(body, b3DefaultShapeDef(), box.base);
				this.boxes.push(body);
			}
		}

		let ballDef = b3DefaultBodyDef();
		ballDef.type = b3_dynamicBody;
		ballDef.position = b3Vec3(1.0, RADIUS, 5.5);
		let ball = b3CreateBody(this.worldId, ballDef);
		let ballShape = b3DefaultShapeDef();
		ballShape.density = 3000.0;
		b3CreateSphereShape(ball, ballShape, b3Sphere(b3Vec3(0.0, 0.0, 0.0), RADIUS));
		return ball;
	}

	override resize(width: f64, height: f64, scale: f64): void {
		this.width = <f32>width;
		this.height = <f32>height;
	}

	override advance(seconds: f64): bool {
		// A tab left in the background must not catch up all at once.
		this.time += Mathf.min(<f32>seconds, <f32>0.1);
		while (this.time >= STEP) {
			this.time -= STEP;
			this.steps++;
			if (this.steps == THROW_AT) {
				b3Body_SetLinearVelocity(this.ball, b3Vec3(-1.5, 5.0, -13.0));
			} else if (this.steps == RESTART_AT) {
				b3DestroyWorld(this.worldId);
				this.worldId = b3CreateWorld(b3DefaultWorldDef());
				this.ball = this.makeWorld();
				this.steps = 0;
			}
			b3World_Step(this.worldId, STEP, 4);
		}
		return true;
	}

	private toScreen(p: b3Vec3): Vector {
		let scale = Mathf.min(this.width / <f32>17.0, this.height / <f32>9.5);
		let x = this.right.x * p.x + this.right.y * p.y + this.right.z * p.z;
		let y = this.up.x * p.x + this.up.y * p.y + this.up.z * p.z;
		return Vector.xy(this.width * <f32>0.5 + x * scale, this.height * <f32>0.62 - y * scale);
	}

	private depth(p: b3Vec3): f32 {
		return this.toCamera.x * p.x + this.toCamera.y * p.y + this.toCamera.z * p.z;
	}

	private nextPath(color: Color): Path {
		if (this.used == this.paths.length) {
			this.paths.push(new Path());
			this.paints.push(new Paint());
		}
		let path = this.paths[this.used];
		path.reset();
		this.paints[this.used].color = color;
		this.used++;
		return path;
	}

	private fill(renderer: Renderer): void {
		renderer.drawPath(this.paths[this.used - 1], this.paints[this.used - 1]);
	}

	private drawGround(renderer: Renderer): void {
		let path = this.nextPath(Color.rgb(43, 41, 38));
		path.moveTo(this.toScreen(b3Vec3(-GROUND, 0.0, -GROUND)));
		path.lineTo(this.toScreen(b3Vec3(GROUND, 0.0, -GROUND)));
		path.lineTo(this.toScreen(b3Vec3(GROUND, 0.0, GROUND)));
		path.lineTo(this.toScreen(b3Vec3(-GROUND, 0.0, GROUND)));
		path.close();
		this.fill(renderer);
	}

	private drawBall(renderer: Renderer): void {
		let center = this.toScreen(b3Body_GetPosition(this.ball));
		let edge = this.toScreen(b3Vec3(0.0, 0.0, 0.0));
		let top = this.toScreen(b3Vec3(this.up.x * RADIUS, this.up.y * RADIUS, this.up.z * RADIUS));
		let radius = edge.y - top.y;
		let path = this.nextPath(Color.rgb(224, 135, 90));
		for (let i = 0; i < 32; ++i) {
			let angle = <f32>i * <f32>(Math.PI / 16.0);
			let point = Vector.xy(center.x + Mathf.cos(angle) * radius, center.y + Mathf.sin(angle) * radius);
			if (i == 0) {
				path.moveTo(point);
			} else {
				path.lineTo(point);
			}
		}
		path.close();
		this.fill(renderer);
	}

	private drawBox(renderer: Renderer, body: b3BodyId): void {
		let position = b3Body_GetPosition(body);
		let rotation = b3Body_GetRotation(body);
		let axes: Array<b3Vec3> = [
			b3RotateVector(rotation, b3Vec3(HALF, 0.0, 0.0)),
			b3RotateVector(rotation, b3Vec3(0.0, HALF, 0.0)),
			b3RotateVector(rotation, b3Vec3(0.0, 0.0, HALF)),
		];
		for (let axis = 0; axis < 3; ++axis) {
			// Of two opposite faces only the one turned to the camera shows.
			let facing: f32 = this.depth(axes[axis]) > 0 ? 1.0 : -1.0;
			let n = axes[axis];
			let u = axes[(axis + 1) % 3];
			let v = axes[(axis + 2) % 3];
			let light = facing * (n.x * <f32>0.5 + n.y * <f32>1.5 - n.z * <f32>0.2);
			let shade = Mathf.max(<f32>0.45, Mathf.min(<f32>1.0, <f32>0.62 + light * <f32>0.5));
			let path = this.nextPath(Color.rgb(<i32>(216.0 * shade), <i32>(210.0 * shade), <i32>(200.0 * shade)));
			for (let i = 0; i < 4; ++i) {
				let a: f32 = i == 0 || i == 3 ? -1.0 : 1.0;
				let b: f32 = (i < 2 ? 1.0 : -1.0) * facing;
				let x = position.x + n.x * facing + u.x * a + v.x * b;
				let y = position.y + n.y * facing + u.y * a + v.y * b;
				let z = position.z + n.z * facing + u.z * a + v.z * b;
				let corner = this.toScreen(b3Vec3(x, y, z));
				if (i == 0) {
					path.moveTo(corner);
				} else {
					path.lineTo(corner);
				}
			}
			path.close();
			this.fill(renderer);
		}
	}

	override draw(renderer: Renderer): void {
		this.used = 0;
		this.drawGround(renderer);

		// Far to near; index BOXES is the ball.
		let order: Array<i32> = [];
		let depths: Array<f32> = [];
		for (let i = 0; i <= BOXES; ++i) {
			let depth = this.depth(b3Body_GetPosition(i == BOXES ? this.ball : this.boxes[i]));
			let at = order.length;
			order.push(i);
			depths.push(depth);
			while (at > 0 && depths[at - 1] > depth) {
				order[at] = order[at - 1];
				depths[at] = depths[at - 1];
				at--;
			}
			order[at] = i;
			depths[at] = depth;
		}
		for (let i = 0; i < order.length; ++i) {
			if (order[i] == BOXES) {
				this.drawBall(renderer);
			} else {
				this.drawBox(renderer, this.boxes[order[i]]);
			}
		}
	}
}
