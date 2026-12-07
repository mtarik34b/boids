package simulation

import "core:fmt"
import    "core:math"
import    "core:math/linalg"
import k2 "karl2d"

BOID_SHAPE :: [4]Vec2{{8, 0}, {-4, -4}, {-1, 0}, {-4, 4}}

COLOR_SLOW :: k2.GRAY
COLOR_FAST :: k2.Color{232, 116, 59, 255}

SPEED_COLOR_MIN       :: f32(0.95 * MAX_SPEED)
SPEED_COLOR_MAX       :: f32(MAX_SPEED)
SPEED_COLOR_SMOOTHING :: f32(0.5)

TRAIL_LEN       :: 16
TRAIL_INTERVAL  :: 0.04
TRAIL_THICKNESS :: f32(1.5)
TRAIL_ALPHA     :: f32(0.5)

premultiply :: proc "contextless" (c: k2.Color, a: f32) -> k2.Color {
	return k2.Color{u8(f32(c.r) * a), u8(f32(c.g) * a), u8(f32(c.b) * a), u8(255 * a)}
}

update_speed_color :: proc "contextless" (boid: ^Boid, dt: f32) {
	target := clamp((linalg.length(boid.vel) - SPEED_COLOR_MIN) / (SPEED_COLOR_MAX - SPEED_COLOR_MIN), 0, 1)
	target = target * target * (3 - 2 * target)
	boid.color_t += (target - boid.color_t) * (1 - math.exp(-dt / SPEED_COLOR_SMOOTHING))
}

speed_color :: proc "contextless" (boid: Boid) -> k2.Color {
	t := boid.color_t
	return k2.Color{
		u8(linalg.lerp(f32(COLOR_SLOW.r), f32(COLOR_FAST.r), t)),
		u8(linalg.lerp(f32(COLOR_SLOW.g), f32(COLOR_FAST.g), t)),
		u8(linalg.lerp(f32(COLOR_SLOW.b), f32(COLOR_FAST.b), t)),
		255,
	}
}

BOID_REACH :: f32(MAX_SPEED * TRAIL_INTERVAL * TRAIL_LEN + 8)

wrap_offsets :: proc "contextless" (pos: Vec2) -> (offsets: [9]Vec2, count: int) {
	for oy in ([3]f32{-H, 0, H}) {
		for ox in ([3]f32{-W, 0, W}) {
			p := pos + Vec2{ox, oy}
			if p.x + BOID_REACH >= 0 && p.x - BOID_REACH <= W && p.y + BOID_REACH >= 0 && p.y - BOID_REACH <= H {
				offsets[count] = {ox, oy}
				count += 1
			}
		}
	}
	return
}

push_trail :: proc "contextless" (boid: ^Boid) {
	boid.trail_head = (boid.trail_head + 1) % TRAIL_LEN
	boid.trail[boid.trail_head] = boid.pos
	boid.trail_count = min(boid.trail_count + 1, TRAIL_LEN)
}

draw_boid_trail :: proc(boid: Boid, offset: Vec2, color: k2.Color, alpha: f32) {
	prev_raw := boid.pos
	prev := boid.pos + offset
	for i in 0..<boid.trail_count {
		p_raw := boid.trail[(boid.trail_head - i + TRAIL_LEN) % TRAIL_LEN]
		p := prev + diff_dir(p_raw, prev_raw)
		t := 1 - f32(i) / TRAIL_LEN
		draw_segment(prev, p, TRAIL_THICKNESS * t, premultiply(color, alpha * TRAIL_ALPHA * t))
		prev_raw = p_raw
		prev = p
	}
}

draw_segment :: proc(start, end: Vec2, thickness: f32, color: k2.Color) {
	dir := linalg.normalize0(end - start)
	n := Vec2{-dir.y, dir.x} * thickness / 2
	k2.draw_triangle({start + n, end + n, end - n}, color)
	k2.draw_triangle({start + n, end - n, start - n}, color)
}

draw_boid :: proc(boid: Boid, offset: Vec2, color: k2.Color) {

	mat_rotate_cw :: proc "contextless" (rad: f32) -> linalg.Matrix2f32 {
		c := linalg.cos(rad)
		s := linalg.sin(rad)

		return linalg.Matrix2f32{
			 c, s,
			-s, c,
		}
	}

	rad := linalg.atan2(boid.vel.y, boid.vel.x)
	rot := mat_rotate_cw(rad)

	shape := BOID_SHAPE
	v: [4]Vec2
	for i in 0..<4 {
		v[i] = boid.pos + offset + shape[i] * rot
	}

	k2.draw_triangle({v[0], v[1], v[2]}, color)
	k2.draw_triangle({v[0], v[2], v[3]}, color)
}

get_fade :: proc(ctx: ^Context) -> u8 {
	fade_in := 1 - (ctx.time - ctx.start_time) / FADE_DURATION
	fade_out := 1 - (ctx.restart_time - ctx.time) / FADE_DURATION
	_fade := clamp(max(fade_in, fade_out), 0, 1)
	return u8(_fade * 255)
}

draw :: proc(ctx: ^Context) {
	k2.clear(k2.BLANK)
	k2.set_camera(k2.Camera{zoom = k2.get_window_scale()})

	fade := get_fade(ctx)
	alpha := 255 - fade
	color := k2.color_alpha(k2.GRAY, alpha)
	a := f32(alpha) / 255

	k2.set_blend_mode(.Premultiplied_Alpha)
	for boid in ctx.boids[:] {
		offsets, count := wrap_offsets(boid.pos)
		for offset in offsets[:count] {
			draw_boid_trail(boid, offset, speed_color(boid), a)
		}
	}
	for boid in ctx.boids[:] {
		offsets, count := wrap_offsets(boid.pos)
		for offset in offsets[:count] {
			draw_boid(boid, offset, premultiply(speed_color(boid), a))
		}
	}
	k2.set_blend_mode(.Alpha)

	current_time := ctx.time - ctx.start_time
	k2.draw_text(fmt.tprintf("%d s", int(current_time)), {10, 10}, font_size = 40, color = color)

	k2.present()
}