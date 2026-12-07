package simulation

import    "core:math"
import    "core:math/linalg"
import    "core:math/rand"
import k2 "karl2d"

Vec2 :: [2]f32

W :: f32(791)
H :: f32(300)

BOID_COUNT :: 250

RESTART_INTERVAL :: 75.0
FADE_DURATION    :: 1.0

MAX_DT :: f32(0.1)

Context :: struct {
	boids:        []Boid,
	perceptions:  [Perception]Perception_Area,
	dt:           f32,
	start_time:   f64,
	restart_time: f64,
	time:         f64,
	trail_time:   f64,
}

main :: proc() {
	ctx: Context

	k2.init(int(W), int(H), "Boid Simulation", {anti_alias=true, window_mode=.Windowed})

	ctx.boids = make([]Boid, BOID_COUNT)

	randomize(ctx.boids[:])

	ctx.restart_time = ctx.start_time + RESTART_INTERVAL

	ctx.perceptions = {
		.Separation = {RADIUS_SEP, f32(FOV_SEP * math.RAD_PER_DEG), WEIGHT_SEP},
		.Alignment  = {RADIUS_ALN, f32(FOV_ALN * math.RAD_PER_DEG), WEIGHT_ALN},
		.Cohesion   = {RADIUS_COH, f32(FOV_COH * math.RAD_PER_DEG), WEIGHT_COH},
	}

	for k2.update() {
		free_all(context.temp_allocator)

		ctx.dt = min(k2.get_frame_time(), MAX_DT)
		ctx.time += f64(ctx.dt)

		if k2.key_went_down(.Escape) || k2.key_went_down(.Q) {
			break
		}

		if k2.key_went_down(.R) {
			ctx.restart_time = min(ctx.restart_time, ctx.time + FADE_DURATION)
		}

		if ctx.time >= ctx.restart_time {
			randomize(ctx.boids[:])
			ctx.start_time = ctx.time
			ctx.restart_time = ctx.time + RESTART_INTERVAL
		}

		for &boid in ctx.boids {
			update_boid(&ctx, &boid)
			update_speed_color(&boid, ctx.dt)
		}

		if ctx.time >= ctx.trail_time {
			ctx.trail_time = ctx.time + TRAIL_INTERVAL
			for &boid in ctx.boids {
				push_trail(&boid)
			}
		}

		draw(&ctx)
	}

	delete(ctx.boids)
	k2.shutdown()
}

randomize :: proc(boids: []Boid) {
	// Random positions and velocities
	for &boid in boids {
		px := rand.float32_range(0, W)
		py := rand.float32_range(0, H)

		boid.pos = {px, py}

		vx := rand.float32_range(-W, W)
		vy := rand.float32_range(-H, H)

		boid.vel = linalg.normalize0(Vec2{vx, vy})
		boid.trail_count = 0
	}
}