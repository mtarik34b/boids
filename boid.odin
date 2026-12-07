package simulation

import "core:math"
import "core:math/linalg"

MAX_SPEED :: 70
MAX_FORCE :: 400
MASS :: 1.0

RADIUS_SEP :: f32(14)
RADIUS_ALN :: f32(25)
RADIUS_COH :: f32(40)
FOV_SEP :: f32(300)
FOV_ALN :: f32(220)
FOV_COH :: f32(300)
WEIGHT_SEP :: f32(300)
WEIGHT_ALN :: f32(200)
WEIGHT_COH :: f32(150)

#assert(RADIUS_SEP < min(W, H) / 2)
#assert(RADIUS_ALN < min(W, H) / 2)
#assert(RADIUS_COH < min(W, H) / 2)

Boid_Index :: distinct int

Boid :: struct {
	pos:         Vec2,
	vel:         Vec2,
	trail:       [TRAIL_LEN]Vec2,
	trail_head:  int,
	trail_count: int,
	color_t:     f32,
}

Perception :: enum {
	Separation,
	Alignment,
	Cohesion,
}

Perception_Area :: struct {
	radius: f32,
	fov:    f32,
	weight: f32,
}

is_neighbor :: proc "contextless" (other, self: ^Boid, radius, fov: f32) -> bool {
	dist := distance(other.pos, self.pos)
	if dist <= radius {
		angle := angle_between(other.pos, self.pos, self.vel)
		if angle < fov / 2 {
			return true
		}
	}
	return false
}

neighborhood :: proc(
	self: ^Boid,
	boids: []Boid,
	perception: Perception_Area,
	allocator := context.temp_allocator,
) -> []Boid_Index {
	neighbors := make([dynamic]Boid_Index, allocator)

	for &other, index in boids {
		if other == self^ { continue }

		if is_neighbor(&other, self, perception.radius, perception.fov) {
			append(&neighbors, Boid_Index(index))
		}
	}

	return neighbors[:]
}

separation_drive :: proc "contextless" (self: ^Boid, boids: []Boid, to_separate: []Boid_Index) -> (sep: Vec2) {
	if len(to_separate) <= 0 { return }

	for i in to_separate {
		other := boids[i]

		d := diff_dir(self.pos, other.pos)

		dist2 := distance2(other.pos, self.pos)
		if dist2 > math.F32_EPSILON {
			sep += d / dist2
		}
	}
	return linalg.normalize0(sep)
}

alignment_drive :: proc "contextless" (self: ^Boid, boids: []Boid, to_align: []Boid_Index) -> (alignment_drive: Vec2) {
	n := f32(len(to_align))
	if n <= 0 { return }

	vel_sum: Vec2
	for i in to_align {
		vel_sum += boids[i].vel
	}

	avg_vel := vel_sum / n

	// contrary to the reference paper, using '+' instead of '-'
	alignment_drive = avg_vel + self.vel
	return linalg.normalize0(alignment_drive)
}

cohesion_drive :: proc "contextless" (self: ^Boid, boids: []Boid, to_cohere: []Boid_Index) -> (coh: Vec2) {
	n := f32(len(to_cohere))
	if n <= 0 { return }

	pos_sum: Vec2
	for i in to_cohere {
		pos_sum += diff_dir(boids[i].pos, self.pos)
	}

	avg_pos := pos_sum / n

	coh = avg_pos
	return linalg.normalize0(coh)
}

acceleration :: proc(ctx: ^Context, boid: ^Boid) -> Vec2 {
	// Get neighborhoods by index
	ns := neighborhood(boid, ctx.boids[:], ctx.perceptions[.Separation])
	na := neighborhood(boid, ctx.boids[:], ctx.perceptions[.Alignment])
	nc := neighborhood(boid, ctx.boids[:], ctx.perceptions[.Cohesion])

	// Calculate drives (by index) according to given perception
	sep := separation_drive(boid, ctx.boids[:], ns[:])
	aln := alignment_drive(boid, ctx.boids[:], na[:])
	coh := cohesion_drive(boid, ctx.boids[:], nc[:])

	// Weighted Sum Action Selection
	net_force: Vec2
	net_force += ctx.perceptions[.Separation].weight * sep
	net_force += ctx.perceptions[.Alignment].weight * aln
	net_force += ctx.perceptions[.Cohesion].weight * coh

	acc := linalg.clamp_length(net_force, MAX_FORCE) / MASS
	return acc
}

velocity :: proc "contextless" (ctx: ^Context, boid: ^Boid, acc: Vec2) -> Vec2 {
	vel := boid.vel + acc * ctx.dt
	return linalg.clamp_length(vel, MAX_SPEED)
}

position :: proc "contextless" (ctx: ^Context, boid: ^Boid, vel: Vec2) -> Vec2 {
	pos := boid.pos + vel * ctx.dt
	pos.x = linalg.mod(pos.x, W)
	pos.y = linalg.mod(pos.y, H)
	return pos
}

update_boid :: proc(ctx: ^Context, boid: ^Boid) {
	acc := acceleration(ctx, boid)
	vel := velocity(ctx, boid, acc)
	pos := position(ctx, boid, vel)

	boid.vel = vel
	boid.pos = pos
}