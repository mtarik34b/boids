package simulation

import "core:math/linalg"

diff_abs :: proc "contextless" (pi, pj: Vec2) -> Vec2 {
	d := linalg.abs(pi - pj)
	d.x = min(d.x, W - d.x)
	d.y = min(d.y, H - d.y)
	return d
}

diff_dir :: proc "contextless" (pi, pj: Vec2) -> Vec2 {
	d: Vec2
	d.x = linalg.mod(pi.x - pj.x + W / 2, W) - W / 2
	d.y = linalg.mod(pi.y - pj.y + H / 2, H) - H / 2
	return d
}

distance :: proc "contextless" (pi, pj: Vec2) -> f32 {
	d := diff_abs(pi, pj)
	return linalg.length(d)
}

distance2 :: proc "contextless" (pi, pj: Vec2) -> f32 {
	d := diff_abs(pi, pj)
	return linalg.length2(d)
}

angle_between :: proc "contextless" (pi, pj, vj: Vec2) -> f32 {
	d := diff_dir(pi, pj)
	nom := linalg.dot(vj, d)
	denom := linalg.length(vj) * distance(pi, pj)
	if denom == 0 {
		return 0
	}
	return linalg.acos(nom / denom)
}