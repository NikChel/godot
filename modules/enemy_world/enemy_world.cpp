#include "enemy_world.h"

#include "core/config/engine.h"
#include "core/object/class_db.h"
#include "core/os/os.h"
#include "servers/navigation_3d/navigation_server_3d.h"

#include <limits>

uint64_t EnemyWorld::_now() {
	return Engine::get_singleton()->get_physics_frames();
}

bool EnemyWorld::_valid(int p_h) const {
	return p_h >= 0 && p_h < (int)alive.size() && alive[p_h];
}

void EnemyWorld::_grow(uint32_t p_size) {
	alive.resize(p_size);
	prio.resize(p_size);
	in_prev.resize(p_size);
	in_curr.resize(p_size);
	in_tick.resize(p_size);
	path_new.resize(p_size);
	path_new_target.resize(p_size);
	path_tick.resize(p_size);
	path_pending.resize(p_size);
	path_new_links.resize(p_size);
	airborne.resize(p_size);
	link_done.resize(p_size);
	follow.resize(p_size);
	backoff_cfg.resize(p_size);
	out_backoff.resize(p_size);
	out_ghost.resize(p_size);
	prev_ghost.resize(p_size);
	out_marks.resize(p_size);
	out_press.resize(p_size);
	prev_marks.resize(p_size);
	prev_press.resize(p_size);
	out_gate.resize(p_size);
	prev_gate.resize(p_size);
	out_vel.resize(p_size);
	out_heading.resize(p_size);
	out_rank.resize(p_size);
	out_yield.resize(p_size);
	out_state.resize(p_size);
	out_wants.resize(p_size);
	out_link.resize(p_size);
	stuck_total.resize(p_size);
	blocked_total.resize(p_size);
	yield_total.resize(p_size);
	start_pos.resize(p_size);
	prev_heading.resize(p_size);
	prev_rank.resize(p_size);
	prev_yield.resize(p_size);
	start_in.resize(p_size);
	prev_state.resize(p_size);
	prev_link.resize(p_size);
}

const EnemyWorld::Input &EnemyWorld::_start(uint32_t p_h, uint64_t p_now) const {
	return in_tick[p_h] == p_now ? in_prev[p_h] : in_curr[p_h];
}

void EnemyWorld::set_navigation(const Ref<NavigationMesh> &p_mesh, RID p_map) {
	column_index.build(p_mesh);
	nav_map = p_map;
}

Vector3 EnemyWorld::column(const Vector3 &p_local, int p_hint) {
	Vector3 p;
	int poly = -1;
	if (column_index.find(p_local, COLUMN_H, p_hint, p, poly)) {
		column_poly = poly;
		return p;
	}
	column_poly = -1;
	return column_engine(p_local);
}

Vector3 EnemyWorld::column_engine(const Vector3 &p_local) const {
	if (!nav_map.is_valid()) {
		return p_local;
	}
	// use_collision = false: с true сервер при промахе отрезка мимо сетки отдаёт Vector3()
	return NavigationServer3D::get_singleton()->map_get_closest_point_to_segment(nav_map,
			p_local + Vector3(0.0f, COLUMN_H, 0.0f), p_local - Vector3(0.0f, COLUMN_H, 0.0f), false);
}

int EnemyWorld::agent_add(const Vector3 &p_local_pos) {
	uint32_t h;
	if (!free_handles.is_empty()) {
		h = free_handles[free_handles.size() - 1];
		free_handles.resize(free_handles.size() - 1);
	} else {
		h = alive.size();
		_grow(h + 1);
	}
	alive[h] = 1;
	prio[h] = next_prio++;
	Input in;
	in.pos = p_local_pos;
	in_prev[h] = in;
	in_curr[h] = in;
	in_tick[h] = UINT64_MAX;
	path_new[h].clear();
	path_pending[h] = 0;
	path_new_links[h].clear();
	airborne[h] = 0;
	link_done[h] = 0;
	out_link[h] = -1;
	prev_link[h] = -1;
	follow[h] = Follow();
	backoff_cfg[h] = Backoff();
	out_backoff[h] = Vector3();
	out_ghost[h] = 0;
	prev_ghost[h] = 0;
	out_marks[h] = 0;
	out_press[h] = 0;
	prev_marks[h] = 0;
	prev_press[h] = 0;
	out_gate[h] = Gate();
	prev_gate[h] = Gate();
	out_vel[h] = Vector3();
	out_heading[h] = Vector3();
	out_rank[h] = prio[h];
	out_yield[h] = 0;
	out_state[h] = AGENT_IDLE;
	out_wants[h] = 0;
	stuck_total[h] = 0;
	blocked_total[h] = 0;
	yield_total[h] = 0;
	prev_heading[h] = Vector3();
	prev_rank[h] = prio[h];
	prev_yield[h] = 0;
	prev_state[h] = AGENT_IDLE;
	return (int)h;
}

void EnemyWorld::agent_remove(int p_h) {
	ERR_FAIL_COND(!_valid(p_h));
	alive[p_h] = 0;
	follow[p_h] = Follow();
	airborne[p_h] = 0;
	link_done[p_h] = 0;
	out_backoff[p_h] = Vector3();
	out_ghost[p_h] = 0;
	free_handles.push_back((uint32_t)p_h);
}

void EnemyWorld::agent_set_backoff(int p_h, real_t p_radius, real_t p_gap, real_t p_gain, real_t p_speed) {
	ERR_FAIL_COND(!_valid(p_h));
	Backoff &c = backoff_cfg[p_h];
	c.radius = MAX(p_radius, (real_t)0.0f);
	c.gap = MAX(p_gap, (real_t)0.0f);
	c.gain = MAX(p_gain, (real_t)0.0f);
	c.speed = MAX(p_speed, (real_t)0.0f);
}

Vector3 EnemyWorld::agent_backoff(int p_h) {
	ERR_FAIL_COND_V(!_valid(p_h), Vector3());
	_ensure_step();
	return out_backoff[p_h];
}

bool EnemyWorld::agent_ghost(int p_h) {
	ERR_FAIL_COND_V(!_valid(p_h), false);
	_ensure_step();
	return out_ghost[p_h] != 0;
}

void EnemyWorld::agent_commit(int p_h, const Vector3 &p_local_pos, const Vector3 &p_goal, bool p_has_goal, real_t p_stop_dist, real_t p_speed) {
	ERR_FAIL_COND(!_valid(p_h));
	const uint64_t now = _now();
	if (in_tick[p_h] != now) {
		in_prev[p_h] = in_curr[p_h];
		in_tick[p_h] = now;
	}
	Input &in = in_curr[p_h];
	in.pos = p_local_pos;
	in.goal = p_goal;
	in.has_goal = p_has_goal;
	in.stop_dist = p_stop_dist;
	in.speed = p_speed;
}

void EnemyWorld::agent_set_path(int p_h, const PackedVector3Array &p_points, const Vector3 &p_target, const PackedInt32Array &p_links) {
	ERR_FAIL_COND(!_valid(p_h));
	path_new[p_h] = p_points;
	path_new_links[p_h] = p_links;
	path_new_target[p_h] = p_target;
	path_tick[p_h] = _now();
	path_pending[p_h] = 1;
}

int EnemyWorld::agent_link(int p_h) {
	ERR_FAIL_COND_V(!_valid(p_h), -1);
	_ensure_step();
	return out_link[p_h];
}

void EnemyWorld::agent_set_airborne(int p_h, bool p_on) {
	ERR_FAIL_COND(!_valid(p_h));
	airborne[p_h] = p_on ? 1 : 0;
}

void EnemyWorld::agent_link_done(int p_h) {
	ERR_FAIL_COND(!_valid(p_h));
	link_done[p_h] = 1;
}

int EnemyWorld::count_near(const Vector3 &p_local, real_t p_r, int p_exclude) {
	_ensure_step();
	const real_t r2 = p_r * p_r;
	int n = 0;
	for (uint32_t j = 0; j < alive.size(); j++) {
		if (!alive[j] || airborne[j] || (int)j == p_exclude) {
			continue;
		}
		const Vector3 d = start_pos[j] - p_local;
		if (Math::abs(d.y) <= NEAR_H && d.x * d.x + d.z * d.z < r2) {
			n++;
		}
	}
	return n;
}

Vector3 EnemyWorld::agent_velocity(int p_h) {
	ERR_FAIL_COND_V(!_valid(p_h), Vector3());
	_ensure_step();
	return out_vel[p_h];
}

int EnemyWorld::agent_state(int p_h) {
	ERR_FAIL_COND_V(!_valid(p_h), AGENT_IDLE);
	_ensure_step();
	return out_state[p_h];
}

bool EnemyWorld::agent_wants_path(int p_h) {
	ERR_FAIL_COND_V(!_valid(p_h), false);
	_ensure_step();
	return out_wants[p_h] != 0;
}

Vector3 EnemyWorld::agent_heading(int p_h) {
	ERR_FAIL_COND_V(!_valid(p_h), Vector3());
	_ensure_step();
	return out_heading[p_h];
}

int64_t EnemyWorld::agent_rank(int p_h) {
	ERR_FAIL_COND_V(!_valid(p_h), 0);
	_ensure_step();
	return out_rank[p_h];
}

bool EnemyWorld::agent_yielding(int p_h) {
	ERR_FAIL_COND_V(!_valid(p_h), false);
	_ensure_step();
	return out_yield[p_h] != 0;
}

int EnemyWorld::agent_stuck_total(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), 0);
	return stuck_total[p_h];
}

int EnemyWorld::agent_blocked_total(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), 0);
	return blocked_total[p_h];
}

int EnemyWorld::agent_yield_total(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), 0);
	return yield_total[p_h];
}

int EnemyWorld::get_agent_count() const {
	return (int)(alive.size() - free_handles.size());
}

void EnemyWorld::_ensure_step() {
	const uint64_t now = _now();
	if (stepped_tick == now) {
		return;
	}
	stepped_tick = now;
	_step();
}

void EnemyWorld::_step() {
	const uint64_t t0 = OS::get_singleton()->get_ticks_usec();
	const uint64_t now = _now();
	const real_t dt = 1.0f / (real_t)Engine::get_singleton()->get_physics_ticks_per_second();
	const uint32_t n = alive.size();
	for (uint32_t h = 0; h < n; h++) {
		if (!alive[h]) {
			continue;
		}
		const Input &in = _start(h, now);
		start_in[h] = in;
		start_pos[h] = in.pos;
		prev_heading[h] = out_heading[h];
		prev_rank[h] = out_rank[h];
		prev_yield[h] = out_yield[h];
		prev_state[h] = out_state[h];
		prev_link[h] = out_link[h];
		prev_ghost[h] = out_ghost[h];
		prev_marks[h] = out_marks[h];
		prev_press[h] = out_press[h];
		prev_gate[h] = out_gate[h];
	}
	for (uint32_t h = 0; h < n; h++) {
		if (alive[h]) {
			_step_agent(h, now, dt);
		}
	}
	last_step_usec = OS::get_singleton()->get_ticks_usec() - t0;
}

void EnemyWorld::_step_agent(uint32_t p_h, uint64_t p_now, real_t p_dt) {
	const Input &in = _start(p_h, p_now);
	Follow &f = follow[p_h];
	out_marks[p_h] = 0;
	out_press[p_h] = 0;
	out_gate[p_h] = Gate();
	if (airborne[p_h]) { // На связи: ведёт тело (EnemyBodies); путь — после приземления
		out_vel[p_h] = Vector3();
		out_heading[p_h] = Vector3();
		out_state[p_h] = AGENT_LINK;
		out_wants[p_h] = 0;
		out_link[p_h] = -1;
		out_backoff[p_h] = Vector3();
		out_ghost[p_h] = 0;
		return;
	}
	if (link_done[p_h]) { // Приземлился: путь с конца связи; путь, спрошенный до связи (от её начала), — мимо
		link_done[p_h] = 0;
		path_pending[p_h] = 0;
		if (f.has_path && _corner_link(f) >= 0) {
			f.corner++;
		}
		f.state = AGENT_MOVE;
		f.hold_by_end = false;
		f.stuck_t = 0.0f;
		f.stuck_from = in.pos;
	}
	if (path_pending[p_h] && path_tick[p_h] < p_now) {
		path_pending[p_h] = 0;
		_adopt_path(p_h, f);
	}
	_neighbors(p_h, in.pos); // И без цели: призраку нужны соседи
	// Приоритет игроков — в любом состоянии: уступка (на сетке), призрак, свой ход к точкам снят
	bool pressed = false;
	out_backoff[p_h] = _keep_on_mesh(f, in.pos, _backoff(p_h, in.pos, pressed), p_dt);
	out_ghost[p_h] = (pressed || (prev_ghost[p_h] && _overlaps(p_h, in.pos))) ? 1 : 0;
	if (!in.has_goal) { // Без цели (замах, удар, оглушение) толпа не ведёт; перекрытые с призраком расходятся
		out_vel[p_h] = _clip_toward(p_h, in.pos, _keep_on_mesh(f, in.pos, _ghost_apart(p_h, in.pos), p_dt));
		out_heading[p_h] = Vector3();
		out_state[p_h] = AGENT_IDLE;
		out_wants[p_h] = 0;
		out_rank[p_h] = prio[p_h];
		out_link[p_h] = -1;
		return;
	}
	_yield_tick(p_h, f, in.pos, p_dt);
	Vector3 w = _follow_tick(p_h, f, in, p_dt);
	if (!column_index.is_empty() || nav_map.is_valid()) {
		w = _onto_mesh(f, in.pos, w, in.speed, p_dt);
	}
	out_vel[p_h] = _clip_toward(p_h, in.pos, w);
	out_state[p_h] = (uint8_t)f.state;
	out_wants[p_h] = _wants_path(f, in) ? 1 : 0;
	out_link[p_h] = f.has_path ? _corner_link(f) : -1;
	out_marks[p_h] = (uint8_t)((f.settled ? MARK_SETTLED : 0) | (f.passage ? MARK_PASSAGE : 0) |
			(f.state == AGENT_HOLD && !f.hold_by_end ? MARK_QUEUE : 0) | (f.state == AGENT_HOLD && f.hold_gate ? MARK_GATE : 0));
}

void EnemyWorld::_adopt_path(uint32_t p_h, Follow &r_f) {
	const Vector<Vector3> &src = path_new[p_h];
	r_f.path.resize(src.size());
	for (int i = 0; i < src.size(); i++) {
		r_f.path[i] = src[i];
	}
	const Vector<int> &lk = path_new_links[p_h];
	r_f.links.resize(r_f.path.size());
	// Связь на последней точке приземления в этом пути не имеет: после неё corner++ ушёл бы за конец пути.
	for (uint32_t i = 0; i < r_f.path.size(); i++) {
		r_f.links[i] = ((int)i < lk.size() && i + 1 < r_f.path.size()) ? lk[i] : -1;
	}
	r_f.path_target = path_new_target[p_h];
	r_f.corner = 1;
	r_f.gate_scan = std::numeric_limits<real_t>::max();
	if (r_f.gate.where == Gate::AHEAD) { // Внутри — то же узкое место и на новом пути
		r_f.gate = Gate();
	}
	r_f.since_path = 0.0f;
	r_f.blocked_t = 0.0f;
	if (r_f.path.size() < 2) {
		r_f.path.clear();
		r_f.links.clear();
		r_f.has_path = false;
		if (r_f.state != AGENT_BLOCKED) {
			blocked_total[p_h]++;
		}
		r_f.state = AGENT_BLOCKED;
	} else {
		r_f.has_path = true;
		if (r_f.state == AGENT_BLOCKED) {
			r_f.state = AGENT_IDLE;
		}
	}
}

void EnemyWorld::_neighbors(uint32_t p_h, const Vector3 &p_pos) {
	nb.clear();
	nb_d2.clear();
	const real_t r2 = SEPARATION_R * SEPARATION_R;
	const uint32_t n = alive.size();
	for (uint32_t j = 0; j < n; j++) {
		if (j == p_h || !alive[j] || airborne[j]) {
			continue;
		}
		const real_t dx = start_pos[j].x - p_pos.x;
		const real_t dz = start_pos[j].z - p_pos.z;
		const real_t d2 = dx * dx + dz * dz;
		if (d2 > r2) {
			continue;
		}
		if (nb.size() >= NEIGHBORS_MAX) {
			if (d2 >= nb_d2[NEIGHBORS_MAX - 1]) {
				continue;
			}
			nb.resize(NEIGHBORS_MAX - 1);
			nb_d2.resize(NEIGHBORS_MAX - 1);
		}
		uint32_t k = nb.size();
		nb.push_back(j);
		nb_d2.push_back(d2);
		while (k > 0 && nb_d2[k - 1] > d2) {
			nb[k] = nb[k - 1];
			nb_d2[k] = nb_d2[k - 1];
			k--;
		}
		nb[k] = j;
		nb_d2[k] = d2;
	}
}

void EnemyWorld::_yield_tick(uint32_t p_h, Follow &r_f, const Vector3 &p_pos, real_t p_dt) {
	const Vector3 &dir = prev_heading[p_h]; // Направление пути прошлого расчёта
	int64_t rank = prio[p_h];
	bool leader_yields = false;
	bool oncoming = false;
	int64_t oncoming_rank = std::numeric_limits<int64_t>::max();
	// У конца пути встречные — толпа, сходящаяся к одной цели, а не конфликт: не уступаем. Кроме прохода: там встречный к
	// другой цели (и идущий впереди, который ему уступает) — конфликт и у конца пути
	const bool near_end = r_f.has_path && _remaining(r_f, p_pos) <= YIELD_MIN_REMAIN;
	if (dir.length_squared() > 0.25f) {
		for (const uint32_t j : nb) {
			Vector3 d = start_pos[j] - p_pos;
			d.y = 0.0f;
			const real_t l = d.length();
			if (l < 1e-4f || l >= SEPARATION_R || d.dot(dir) / l <= AHEAD_COS) {
				continue;
			}
			const real_t c = prev_heading[j].dot(dir);
			if (c >= FOLLOW_COS) {
				rank = MIN(rank, prev_rank[j]);
				leader_yields = leader_yields || (near_end ? prev_yield[j] == YIELD_PASSAGE : prev_yield[j] != YIELD_NONE);
			} else if (c <= ONCOMING_COS) {
				const bool passage = r_f.passage || (prev_marks[j] & MARK_PASSAGE) != 0;
				if (near_end && !(passage && start_in[j].goal.distance_to(start_in[p_h].goal) > HOLD_SAME_GOAL)) {
					continue;
				}
				oncoming = true;
				oncoming_rank = MIN(oncoming_rank, prev_rank[j]);
			}
		}
	}
	out_rank[p_h] = rank;
	if (near_end && !oncoming && !leader_yields && !(r_f.yielding && r_f.yield_passage)) {
		r_f.yielding = false;
		r_f.conflict_t = 0.0f;
		out_yield[p_h] = YIELD_NONE;
		return;
	}
	if (r_f.yielding) {
		r_f.yield_t += p_dt;
		r_f.clear_t = (oncoming || leader_yields) ? 0.0f : r_f.clear_t + p_dt;
		if (r_f.clear_t >= CLEAR_S || r_f.yield_t >= MAX_S) {
			r_f.yielding = false;
			r_f.conflict_t = 0.0f;
		}
	} else {
		r_f.conflict_t = (oncoming && oncoming_rank < rank) ? r_f.conflict_t + p_dt : 0.0f;
		if (leader_yields || r_f.conflict_t >= CONFLICT_S) {
			r_f.yielding = true;
			r_f.yield_passage = near_end;
			yield_total[p_h]++;
			r_f.yield_t = 0.0f;
			r_f.clear_t = 0.0f;
		}
	}
	out_yield[p_h] = r_f.yielding ? (r_f.yield_passage ? YIELD_PASSAGE : YIELD_PATH) : YIELD_NONE;
}

Vector3 EnemyWorld::_follow_tick(uint32_t p_h, Follow &r_f, const Input &p_in, real_t p_dt) {
	const Vector3 &pos = p_in.pos;
	r_f.since_path += p_dt;
	if (r_f.state == AGENT_BLOCKED) {
		r_f.blocked_t += p_dt;
	}
	_settle(r_f, p_in);
	if (_flat(p_in.goal - pos).length() <= p_in.stop_dist || r_f.state == AGENT_BLOCKED || !r_f.has_path || _gives_way(r_f, p_in)) {
		out_heading[p_h] = Vector3();
		r_f.passage = false;
		r_f.passage_known = false;
		r_f.gate = Gate();
		if (r_f.state != AGENT_BLOCKED) {
			r_f.state = AGENT_IDLE;
		}
		_track_stuck(p_h, r_f, pos, 0.0f, p_dt);
		return _separation(pos);
	}
	_advance(r_f, pos);
	const uint32_t n = r_f.path.size();
	const Vector3 corner = r_f.path[r_f.corner];
	const Vector3 dir = _flat(corner - pos).normalized();
	const int link = _corner_link(r_f);
	const real_t to_corner = _flat(corner - pos).length();
	if (link >= 0 && to_corner <= LINK_REACH) { // У входа связи: стоит, связь ведёт тело (EnemyBodies)
		out_heading[p_h] = Vector3();
		r_f.state = AGENT_LINK;
		_track_stuck(p_h, r_f, pos, 0.0f, p_dt);
		return _overlap(pos) + _ghost_apart(p_h, pos);
	}
	// Конец пути (цель вне сетки) — дальше не пройти: стоим, как и в очереди за стоящим соседом
	const bool at_end = (uint32_t)r_f.corner == n - 1 && to_corner <= CORNER_REACH;
	const real_t left = _remaining(r_f, pos);
	const uint8_t press = _press_tick(r_f, pos, !nb.is_empty() && _in_passage(r_f, pos, dir), p_dt); // Один — мерить незачем
	if (!nb.is_empty()) {
		_gate_tick(r_f, pos, dir, left);
		out_gate[p_h] = r_f.gate;
	}
	if (_hold_tick(p_h, r_f, p_in, dir, at_end, left, p_dt)) {
		r_f.hold_t = r_f.state == AGENT_HOLD ? r_f.hold_t + p_dt : 0.0f;
		if (r_f.hold_t >= PRESS_RETRY_S) { // Постояли — подпёртые снова пробуют пройти дальше
			r_f.hold_t = 0.0f;
			r_f.stuck_run = 0;
		}
		out_heading[p_h] = Vector3();
		r_f.state = AGENT_HOLD;
		_track_stuck(p_h, r_f, pos, 0.0f, p_dt);
		// Пропуская вперёд, расступаются перед идущим; в прочих очередях стоящие друг друга не толкают
		return (r_f.hold_gate ? _separation(pos) : _overlap(pos)) + _ghost_apart(p_h, pos);
	}
	out_heading[p_h] = dir;
	const Vector3 sep = _separation(pos);
	if (r_f.yielding) {
		r_f.state = AGENT_YIELD;
		_track_stuck(p_h, r_f, pos, 0.0f, p_dt);
		return -dir * YIELD_SPEED + sep;
	}
	r_f.state = AGENT_MOVE;
	out_press[p_h] = press;
	real_t s = p_in.speed;
	const bool reaches = !r_f.path.is_empty() && r_f.path[n - 1].distance_to(r_f.path_target) <= REACH_TOL;
	if (reaches) {
		s = p_in.speed * CLAMP((left - p_in.stop_dist) / SLOW_DIST, 0.0f, 1.0f);
	}
	if (link >= 0) { // К началу связи — замедляясь: тело стоит у входа, а не проскакивает к краю
		s = MIN(s, p_in.speed * CLAMP(to_corner / SLOW_DIST, LINK_SLOW_MIN, 1.0f));
	}
	const Vector3 want = dir * s + sep + _keep_right(pos, dir);
	_track_stuck(p_h, r_f, pos, want.length(), p_dt);
	return want;
}

Vector3 EnemyWorld::_separation(const Vector3 &p_pos) const {
	Vector3 out;
	for (const uint32_t j : nb) {
		const Vector3 d = _flat(p_pos - start_pos[j]);
		const real_t l = d.length();
		if (l < 1e-4f || l >= SEPARATION_R) {
			continue;
		}
		out += d / l * SEPARATION_GAIN * (1.0f - l / SEPARATION_R);
	}
	return out;
}

Vector3 EnemyWorld::_keep_right(const Vector3 &p_pos, const Vector3 &p_dir) const {
	const Vector3 right(-p_dir.z, 0.0f, p_dir.x); // forward × up: при взгляде на −Z право — +X
	Vector3 out;
	for (const uint32_t j : nb) {
		const Vector3 d = _flat(start_pos[j] - p_pos);
		const real_t l = d.length();
		if (l < 1e-4f || l >= SEPARATION_R) {
			continue;
		}
		if (d.dot(p_dir) / l > 0.5f) {
			out += right * SIDE_GAIN * (1.0f - l / SEPARATION_R);
		}
	}
	return out;
}

// Стояние (HOLD), три повода. У конца пути (p_at_end): стоим, пока конец (новый путь за ушедшей целью) не ушёл
// дальше TARGET_MOVED — у недостижимой цели конец пути — ближайшая к ней точка сетки, цель ходит по недоступному
// месту — передние стоят, пока эта точка рядом; оттеснили от места дальше HOLD_SHOVED — возвращаемся. В очереди
// (_queued): стоим, пока впереди стоят; свободно HOLD_LEAVE_S подряд — идём. Перед узким местом (_gate_taken): стоим, пока
// опережающий не ушёл вперёд, и идём сразу. p_left — остаток пути. true — стоим в этом тике.
bool EnemyWorld::_hold_tick(uint32_t p_h, Follow &r_f, const Input &p_in, const Vector3 &p_dir, bool p_at_end, real_t p_left, real_t p_dt) const {
	const Vector3 &end = r_f.path[r_f.path.size() - 1];
	const bool holding = r_f.state == AGENT_HOLD;
	r_f.hold_gate = false;
	if (holding && r_f.hold_by_end && end.distance_to(r_f.hold_end) <= TARGET_MOVED && _flat(r_f.hold_end - p_in.pos).length() <= HOLD_SHOVED) {
		r_f.hold_free_t = 0.0f;
		return true;
	}
	if (p_at_end) {
		if (!holding) {
			r_f.yielding = false;
		}
		r_f.hold_by_end = true;
		r_f.hold_end = end;
		r_f.hold_free_t = 0.0f;
		return true;
	}
	r_f.hold_by_end = false;
	if (_gate_taken(p_h)) {
		r_f.hold_gate = true;
		r_f.hold_free_t = HOLD_LEAVE_S;
		return true;
	}
	const bool queued = _queued(r_f, p_in, p_dir, p_left);
	if (!holding) {
		if (queued) {
			r_f.hold_free_t = 0.0f;
			r_f.yielding = false;
		}
		return queued;
	}
	r_f.hold_free_t = queued ? 0.0f : r_f.hold_free_t + p_dt;
	return r_f.hold_free_t < HOLD_LEAVE_S;
}

// Очередь, два повода. У конца пути (≤ HOLD_QUEUE_REMAIN) прямо впереди (ближе HOLD_AHEAD_R, в секторе AHEAD_COS)
// стоит пришедший сосед (_arrived), который ждёт ту же цель (цели ближе HOLD_SAME_GOAL) или цели не имеет (бьёт). У
// связи (угол пути — её начало, до него ≤ HOLD_QUEUE_REMAIN): впереди стоит сосед, ждущий ту же связь (у входа —
// AGENT_LINK, или уже в очереди к ней — HOLD). У конца пути очередь не держит, пока место впереди пробуют (PRESS_TRIES):
// подпёртого из прохода (press_t); в проходе — за стоящим в очереди на просторе (он пойдёт дальше: его подпирают).
bool EnemyWorld::_queued(const Follow &p_f, const Input &p_in, const Vector3 &p_dir, real_t p_left) const {
	if (p_dir.length_squared() < 0.25f) {
		return false;
	}
	const int link = _corner_link(p_f);
	const bool near_link = link >= 0 && _flat(p_f.path[p_f.corner] - p_in.pos).length() <= HOLD_QUEUE_REMAIN;
	const bool tries = p_f.stuck_run < PRESS_TRIES;
	const bool near_end = p_left <= HOLD_QUEUE_REMAIN && !(tries && !p_f.passage && p_f.press_t > 0.0f);
	if (!near_link && !near_end) {
		return false;
	}
	for (const uint32_t j : nb) {
		const Vector3 d = _flat(start_pos[j] - p_in.pos);
		const real_t l = d.length();
		if (l < 1e-4f || l >= HOLD_AHEAD_R || d.dot(p_dir) / l <= AHEAD_COS) {
			continue;
		}
		if (near_link && prev_link[j] == link && (prev_state[j] == AGENT_LINK || prev_state[j] == AGENT_HOLD)) {
			return true;
		}
		if (!near_end || !_arrived(j) || (prev_marks[j] & MARK_GATE)) {
			continue;
		}
		if (tries && p_f.passage && (prev_marks[j] & (MARK_QUEUE | MARK_PASSAGE)) == MARK_QUEUE) {
			continue;
		}
		const Input &o = start_in[j];
		if (!o.has_goal || o.goal.distance_to(p_in.goal) <= HOLD_SAME_GOAL) {
			return true;
		}
	}
	return false;
}

// Сосед пришёл (прошлый расчёт): стоит в HOLD, или IDLE без цели (бьёт, замахивается) или у своей цели. IDLE с
// целью вдали (ждёт первый путь после спавна) — не пришёл: за ним очередь не встаёт.
bool EnemyWorld::_arrived(uint32_t p_j) const {
	if (prev_state[p_j] == AGENT_HOLD) {
		return true;
	}
	if (prev_state[p_j] != AGENT_IDLE) {
		return false;
	}
	const Input &o = start_in[p_j];
	return !o.has_goal || _flat(o.goal - o.pos).length() <= o.stop_dist;
}

// Пришёл к цели (у остановки): остаётся пришедшим, пока цель на месте, — как бы далеко его ни оттеснили. Идущий, обходя,
// толкает его перед собой метр-два; предел на этом пути снова сделал бы его встречным, который не уступает.
void EnemyWorld::_settle(Follow &r_f, const Input &p_in) const {
	if (_flat(p_in.goal - p_in.pos).length() - p_in.stop_dist <= SETTLED_EPS) {
		r_f.settled = true;
		r_f.settled_goal = p_in.goal;
	} else if (p_in.goal.distance_to(r_f.settled_goal) > CORNER_REACH) {
		r_f.settled = false;
	}
}

// Пришедший стоит, где оттеснили, пока рядом (соседи — SEPARATION_R) идёт кто-то ещё не пришедший к другой цели.
bool EnemyWorld::_gives_way(const Follow &p_f, const Input &p_in) const {
	if (!p_f.settled) {
		return false;
	}
	for (const uint32_t j : nb) {
		if (prev_heading[j].length_squared() > 0.25f && !(prev_marks[j] & MARK_SETTLED) &&
				start_in[j].goal.distance_to(p_in.goal) > HOLD_SAME_GOAL) {
			return true;
		}
	}
	return false;
}

// Проход: сетка поперёк пути уже PASSAGE_W. Меряется от агента в обе стороны шагами PASSAGE_STEP до края сетки (по высоте —
// от точки прошлого шага); заново — через PASSAGE_RECHECK хода.
bool EnemyWorld::_in_passage(Follow &r_f, const Vector3 &p_pos, const Vector3 &p_dir) const {
	if (r_f.passage_known && _flat(p_pos - r_f.passage_at).length_squared() < PASSAGE_RECHECK * PASSAGE_RECHECK) {
		return r_f.passage;
	}
	r_f.passage_known = true;
	r_f.passage_at = p_pos;
	r_f.passage_w = _width(p_pos, p_dir, PASSAGE_W);
	r_f.passage = r_f.passage_w < PASSAGE_W;
	return r_f.passage;
}

// Ширина сетки поперёк p_dir через точку p_at; p_limit и шире — дальше не мерит. Без сетки или направления — p_limit.
real_t EnemyWorld::_width(const Vector3 &p_at, const Vector3 &p_dir, real_t p_limit) const {
	if (column_index.is_empty() || p_dir.length_squared() < 0.25f) {
		return p_limit;
	}
	const Vector3 right(-p_dir.z, 0.0f, p_dir.x);
	real_t width = 0.0f;
	for (int side = -1; side <= 1; side += 2) {
		Vector3 from = p_at;
		for (int i = 0; i < PASSAGE_STEPS; i++) {
			const Vector3 to = from + right * (PASSAGE_STEP * side);
			Vector3 at;
			int poly = -1;
			if (!column_index.snap(to, COLUMN_H, PASSAGE_STEP, at, poly)) {
				break;
			}
			const real_t off = _flat(at - to).length();
			width += PASSAGE_STEP - off;
			if (width >= p_limit) {
				return p_limit;
			}
			if (off > MESH_EPS) {
				break;
			}
			from = at;
		}
	}
	return width;
}

// Точка пути в p_ahead от агента и направление пути в ней; за началом связи и за концом пути — false.
bool EnemyWorld::_path_point(const Follow &p_f, const Vector3 &p_pos, real_t p_ahead, Vector3 &r_at, Vector3 &r_dir) const {
	Vector3 from = p_pos;
	for (uint32_t i = (uint32_t)p_f.corner; i < p_f.path.size(); i++) {
		const Vector3 &to = p_f.path[i];
		const Vector3 seg = _flat(to - from);
		const real_t l = seg.length();
		if (l > 1e-4f && p_ahead <= l) {
			r_at = from.lerp(to, p_ahead / l);
			r_dir = seg / l;
			return true;
		}
		if (p_f.links[i] >= 0) {
			return false;
		}
		p_ahead -= l;
		from = to;
	}
	return false;
}

// Узкое место агента: впереди (до GATE_R по пути) — начало, найденное шагами GATE_STEP; каждый кусок пути меряется один раз.
// Внутри — пока сетка вокруг узкая. Зовётся после _in_passage (ширина у агента — его).
void EnemyWorld::_gate_tick(Follow &r_f, const Vector3 &p_pos, const Vector3 &p_dir, real_t p_left) const {
	Gate &g = r_f.gate;
	const bool narrow = r_f.passage_w < GATE_W;
	if (g.where == Gate::INSIDE && (!narrow || g.dir.dot(p_dir) <= 0.0f)) { // Прошёл или повернул назад
		g = Gate();
	}
	if (g.where == Gate::NONE && narrow) { // Уже внутри, начало не видел
		g.where = Gate::INSIDE;
		g.mouth = p_pos;
		g.dir = p_dir;
	}
	if (g.where == Gate::NONE) {
		r_f.gate_scan = MIN(r_f.gate_scan, p_left);
		while (g.where == Gate::NONE && p_left - r_f.gate_scan < GATE_R) {
			real_t wide = r_f.gate_scan; // Остаток пути: у широкого — больше
			real_t tight = wide - GATE_STEP;
			Vector3 at;
			Vector3 dir;
			if (!_path_point(r_f, p_pos, p_left - tight, at, dir)) {
				return;
			}
			if (_width(at, dir, GATE_W) >= GATE_W) {
				r_f.gate_scan = tight;
				continue;
			}
			g.where = Gate::AHEAD;
			g.mouth = at;
			g.dir = dir;
			for (int i = 0; i < GATE_REFINE; i++) {
				const real_t mid = (wide + tight) * 0.5f;
				if (_path_point(r_f, p_pos, p_left - mid, at, dir) && _width(at, dir, GATE_W) < GATE_W) {
					tight = mid;
					g.mouth = at;
					g.dir = dir;
				} else {
					wide = mid;
				}
			}
			r_f.gate_end = tight;
		}
	}
	if (g.where == Gate::AHEAD) {
		g.left = p_left - r_f.gate_end;
		if (g.left <= 0.0f) {
			g.where = Gate::INSIDE;
			r_f.passage_known = false; // Ширина у агента — ещё от подхода
		}
	}
}

// Узкое место занято: сосед идёт в ту же сторону через него же и опережает меньше, чем на GATE_GAP. Обе стороны — по прошлому
// расчёту: опережает один из двоих, оба разом не ждут. Впереди — по пути до начала, внутри — вдоль прохода.
bool EnemyWorld::_gate_taken(uint32_t p_h) const {
	const Gate &g = prev_gate[p_h];
	if (g.where == Gate::NONE) {
		return false;
	}
	for (const uint32_t j : nb) {
		const Gate &o = prev_gate[j];
		if (o.where == Gate::NONE || o.dir.dot(g.dir) <= 0.0f || (g.where == Gate::INSIDE && o.where == Gate::AHEAD)) {
			continue;
		}
		real_t gap = 0.0f;
		if (g.where == Gate::INSIDE) {
			if (Math::abs(start_pos[j].y - start_pos[p_h].y) > NEAR_H) {
				continue;
			}
			gap = _flat(start_pos[j] - start_pos[p_h]).dot((g.dir + o.dir).normalized());
		} else {
			if (o.mouth.distance_to(g.mouth) > GATE_SAME_R) {
				continue;
			}
			gap = o.where == Gate::AHEAD ? g.left - o.left : g.left + MAX(_flat(start_pos[j] - o.mouth).dot(o.dir), (real_t)0.0f);
		}
		if (gap < GATE_GAP && (gap > 0.0f || (gap == 0.0f && j < p_h))) {
			return true;
		}
	}
	return false;
}

// Сколько звеньев подпирает агент, если идёт: в проходе — PRESS_HOPS, иначе на звено меньше того, кто подпирает его сзади
// (сосед прошлого расчёта ближе HOLD_AHEAD_R, агент — у него впереди). Счёт звеньев гасит кольцо из двоих, подпирающих друг
// друга. Застрял PRESS_TRIES раз — места нет, не подпирает.
uint8_t EnemyWorld::_press_tick(Follow &r_f, const Vector3 &p_pos, bool p_passage, real_t p_dt) const {
	uint8_t behind = 0;
	for (const uint32_t j : nb) {
		if (prev_press[j] <= behind + 1) {
			continue;
		}
		const Vector3 d = _flat(p_pos - start_pos[j]);
		const real_t l = d.length();
		if (l < 1e-4f || l >= HOLD_AHEAD_R || d.dot(prev_heading[j]) / l <= AHEAD_COS) {
			continue;
		}
		behind = (uint8_t)(prev_press[j] - 1);
	}
	r_f.press_t = behind > 0 ? PRESS_KEEP_S : MAX(r_f.press_t - p_dt, (real_t)0.0f);
	if (r_f.stuck_run >= PRESS_TRIES) {
		return 0;
	}
	return p_passage ? PRESS_HOPS : behind;
}

// Стоящего толкает только идущий сосед ближе OVERLAP_R: пришедшие (стоят, бьют) друг друга не толкают — врозь их
// держат тела (иначе соседи вплотную толкаются вечно и тело не уходит в покой).
Vector3 EnemyWorld::_overlap(const Vector3 &p_pos) const {
	Vector3 out;
	for (const uint32_t j : nb) {
		if (_arrived(j)) {
			continue;
		}
		const Vector3 d = _flat(p_pos - start_pos[j]);
		const real_t l = d.length();
		if (l < 1e-4f || l >= OVERLAP_R) {
			continue;
		}
		out += d / l * SEPARATION_GAIN * (1.0f - l / OVERLAP_R);
	}
	return out;
}

void EnemyWorld::_advance(Follow &r_f, const Vector3 &p_pos) const {
	const int n = (int)r_f.path.size();
	while (r_f.corner < n - 1) {
		if (_corner_link(r_f) >= 0) {
			break; // Начало связи не пропускаем: у него стоят, связь проходит тело
		}
		const Vector3 &a = r_f.path[r_f.corner - 1];
		const Vector3 &b = r_f.path[r_f.corner];
		const Vector3 ab = _flat(b - a);
		const real_t t = _flat(p_pos - a).dot(ab) / MAX(ab.length_squared(), 1e-6f);
		if (t >= 1.0f || _flat(b - p_pos).length() <= CORNER_REACH) {
			r_f.corner++;
		} else {
			break;
		}
	}
}

real_t EnemyWorld::_remaining(const Follow &p_f, const Vector3 &p_pos) const {
	real_t r = _flat(p_f.path[p_f.corner] - p_pos).length();
	for (uint32_t i = (uint32_t)p_f.corner; i + 1 < p_f.path.size(); i++) {
		r += _flat(p_f.path[i + 1] - p_f.path[i]).length();
	}
	return r;
}

int EnemyWorld::_corner_link(const Follow &p_f) const {
	return (uint32_t)p_f.corner < p_f.links.size() ? p_f.links[p_f.corner] : -1;
}

real_t EnemyWorld::_off_path(const Follow &p_f, const Vector3 &p_pos) const {
	const Vector3 &a = p_f.path[p_f.corner - 1];
	const Vector3 &b = p_f.path[p_f.corner];
	const Vector3 ab = _flat(b - a);
	const real_t t = CLAMP(_flat(p_pos - a).dot(ab) / MAX(ab.length_squared(), 1e-6f), 0.0f, 1.0f);
	return _flat(p_pos - (a + (b - a) * t)).length();
}

bool EnemyWorld::_wants_path(const Follow &p_f, const Input &p_in) const {
	if (p_f.state == AGENT_BLOCKED) {
		return p_f.blocked_t >= BLOCKED_REPATH_S;
	}
	if (p_f.state == AGENT_HOLD) {
		return p_f.path_target.distance_to(p_in.goal) > TARGET_MOVED; // Стоим — путь только за ушедшей целью
	}
	if (p_f.state == AGENT_LINK) {
		return false; // У входа связи путь не меняем (закрытая связь — EnemyBodies спрашивает сам)
	}
	if (_flat(p_in.goal - p_in.pos).length() <= p_in.stop_dist) {
		return false;
	}
	if (!p_f.has_path) {
		return true;
	}
	if (p_f.since_path >= REPATH_S) {
		return true;
	}
	if (p_f.path_target.distance_to(p_in.goal) > TARGET_MOVED) {
		return true;
	}
	return _off_path(p_f, p_in.pos) > OFF_PATH;
}

void EnemyWorld::_track_stuck(uint32_t p_h, Follow &r_f, const Vector3 &p_pos, real_t p_want_speed, real_t p_dt) {
	if (r_f.state != AGENT_MOVE || p_want_speed < STUCK_SPEED) {
		r_f.stuck_t = 0.0f;
		r_f.stuck_from = p_pos;
		return;
	}
	r_f.stuck_t += p_dt;
	if (r_f.stuck_t < STUCK_S) {
		return;
	}
	const real_t moved = _flat(p_pos - r_f.stuck_from).length();
	r_f.stuck_t = 0.0f;
	r_f.stuck_from = p_pos;
	if (moved >= STUCK_MOVE) {
		r_f.stuck_run = 0;
		return;
	}
	r_f.stuck_run++;
	stuck_total[p_h]++;
	r_f.path.clear(); // Новый путь — в ближайший слот
	r_f.links.clear();
	r_f.has_path = false;
	if (r_f.stuck_run >= STUCK_LIMIT) {
		r_f.stuck_run = 0;
		r_f.state = AGENT_BLOCKED;
		r_f.blocked_t = 0.0f;
		blocked_total[p_h]++;
	}
}

// Шаг не уводит с сетки: дальше OFF_MESH_DIRECT от неё — к ближайшей её точке напрямую; шаг за край —
// срезается к ближайшей точке края (скорость не больше желаемой). Точки сетки — по вертикали (column).
Vector3 EnemyWorld::_onto_mesh(Follow &r_f, const Vector3 &p_pos, const Vector3 &p_w, real_t p_speed, real_t p_dt) {
	const Vector3 on = column(p_pos, r_f.hint);
	r_f.hint = column_poly;
	const Vector2 off(on.x - p_pos.x, on.z - p_pos.z);
	if (off.length() > OFF_MESH_DIRECT) {
		const Vector2 o = off.normalized() * p_speed;
		return Vector3(o.x, 0.0f, o.y);
	}
	if (p_w.length_squared() < 1e-6f) {
		return p_w;
	}
	const Vector3 next = p_pos + p_w * p_dt;
	const Vector3 c = column(next, r_f.hint);
	if (Vector2(c.x - next.x, c.z - next.z).length() <= MESH_EPS) {
		return p_w;
	}
	return (Vector3(c.x - p_pos.x, 0.0f, c.z - p_pos.z) / p_dt).limit_length(p_w.length());
}

// --- Приоритет игроков ---

// Скорость уступки: каждая точка ближе касания + зазора (по высоте ±BACKOFF_H) — от неё min(gain · глубина, speed);
// сумма — не длиннее speed; идущая на агента точка — плюс перенос (EnemyBackoff::carry_along). r_pressed — точка глубже
// PRESS_EPS (и на её оси: направления нет — скорости нет).
Vector3 EnemyWorld::_backoff(uint32_t p_h, const Vector3 &p_pos, bool &r_pressed) const {
	return backoff_cfg[p_h].velocity(p_pos, prio_points, r_pressed, prio_vels);
}

// Свой ход агента к точкам, которые его теснят (ближе касания + зазора), снят: игрок главнее.
Vector3 EnemyWorld::_clip_toward(uint32_t p_h, const Vector3 &p_pos, const Vector3 &p_w) const {
	return backoff_cfg[p_h].clip_toward(p_pos, p_w, prio_points);
}

// Перекрыт с соседом (ближе суммы радиусов касания, по высоте ±BACKOFF_H; соседи — _neighbors).
bool EnemyWorld::_overlaps(uint32_t p_h, const Vector3 &p_pos) const {
	for (const uint32_t j : nb) {
		const Vector3 &q = start_pos[j];
		const real_t r = backoff_cfg[p_h].radius + backoff_cfg[j].radius;
		if (Math::abs(q.y - p_pos.y) <= BACKOFF_H && _flat(q - p_pos).length_squared() < r * r) {
			return true;
		}
	}
	return false;
}

// Перекрытые с призраком (прошлого расчёта: агент или сосед) расходятся — как разведение, но не медленнее
// GHOST_APART_MIN, до касания (дальше — ничего). В обычной толпе соседей ближе касания нет (их держат тела), поведение без
// уступок прежнее.
Vector3 EnemyWorld::_ghost_apart(uint32_t p_h, const Vector3 &p_pos) const {
	Vector3 out;
	for (const uint32_t j : nb) {
		if (!prev_ghost[p_h] && !prev_ghost[j]) {
			continue;
		}
		const Vector3 &q = start_pos[j];
		if (Math::abs(q.y - p_pos.y) > BACKOFF_H) {
			continue;
		}
		const real_t r = backoff_cfg[p_h].radius + backoff_cfg[j].radius;
		const Vector3 d = _flat(p_pos - q);
		const real_t l = d.length();
		if (l < 1e-4f || l >= r) {
			continue;
		}
		out += d / l * MAX(SEPARATION_GAIN * (1.0f - l / r), GHOST_APART_MIN);
	}
	return out;
}

// Скорость не уводит с сетки (как шаг _onto_mesh): шаг за край — к ближайшей точке края, не быстрее. Сетки нет — как есть.
Vector3 EnemyWorld::_keep_on_mesh(Follow &r_f, const Vector3 &p_pos, const Vector3 &p_v, real_t p_dt) {
	if (p_v.length_squared() < 1e-8f || (column_index.is_empty() && !nav_map.is_valid())) {
		return p_v;
	}
	const Vector3 next = p_pos + p_v * p_dt;
	const Vector3 c = column(next, r_f.hint);
	r_f.hint = column_poly;
	if (Vector2(c.x - next.x, c.z - next.z).length() <= MESH_EPS) {
		return p_v;
	}
	return (Vector3(c.x - p_pos.x, 0.0f, c.z - p_pos.z) / p_dt).limit_length(p_v.length());
}

void EnemyWorld::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_navigation", "mesh", "map"), &EnemyWorld::set_navigation);
	ClassDB::bind_method(D_METHOD("column", "local", "hint"), &EnemyWorld::column);
	ClassDB::bind_method(D_METHOD("get_column_poly"), &EnemyWorld::get_column_poly);
	ClassDB::bind_method(D_METHOD("column_engine", "local"), &EnemyWorld::column_engine);
	ClassDB::bind_method(D_METHOD("agent_add", "local_pos"), &EnemyWorld::agent_add);
	ClassDB::bind_method(D_METHOD("agent_remove", "handle"), &EnemyWorld::agent_remove);
	ClassDB::bind_method(D_METHOD("agent_commit", "handle", "local_pos", "goal", "has_goal", "stop_dist", "speed"), &EnemyWorld::agent_commit);
	ClassDB::bind_method(D_METHOD("agent_set_path", "handle", "points", "target", "links"), &EnemyWorld::agent_set_path, DEFVAL(PackedInt32Array()));
	ClassDB::bind_method(D_METHOD("agent_link", "handle"), &EnemyWorld::agent_link);
	ClassDB::bind_method(D_METHOD("agent_set_airborne", "handle", "on"), &EnemyWorld::agent_set_airborne);
	ClassDB::bind_method(D_METHOD("agent_link_done", "handle"), &EnemyWorld::agent_link_done);
	ClassDB::bind_method(D_METHOD("count_near", "local", "radius", "exclude"), &EnemyWorld::count_near);
	ClassDB::bind_method(D_METHOD("agent_velocity", "handle"), &EnemyWorld::agent_velocity);
	ClassDB::bind_method(D_METHOD("agent_state", "handle"), &EnemyWorld::agent_state);
	ClassDB::bind_method(D_METHOD("agent_wants_path", "handle"), &EnemyWorld::agent_wants_path);
	ClassDB::bind_method(D_METHOD("agent_heading", "handle"), &EnemyWorld::agent_heading);
	ClassDB::bind_method(D_METHOD("agent_rank", "handle"), &EnemyWorld::agent_rank);
	ClassDB::bind_method(D_METHOD("agent_yielding", "handle"), &EnemyWorld::agent_yielding);
	ClassDB::bind_method(D_METHOD("agent_stuck_total", "handle"), &EnemyWorld::agent_stuck_total);
	ClassDB::bind_method(D_METHOD("agent_blocked_total", "handle"), &EnemyWorld::agent_blocked_total);
	ClassDB::bind_method(D_METHOD("agent_yield_total", "handle"), &EnemyWorld::agent_yield_total);
	ClassDB::bind_method(D_METHOD("set_priority_points", "points", "velocities"), &EnemyWorld::set_priority_points, DEFVAL(PackedVector3Array()));
	ClassDB::bind_method(D_METHOD("agent_set_backoff", "handle", "radius", "gap", "gain", "speed"), &EnemyWorld::agent_set_backoff);
	ClassDB::bind_method(D_METHOD("agent_backoff", "handle"), &EnemyWorld::agent_backoff);
	ClassDB::bind_method(D_METHOD("agent_ghost", "handle"), &EnemyWorld::agent_ghost);
	ClassDB::bind_method(D_METHOD("get_agent_count"), &EnemyWorld::get_agent_count);
	ClassDB::bind_method(D_METHOD("get_last_step_usec"), &EnemyWorld::get_last_step_usec);

	BIND_ENUM_CONSTANT(AGENT_IDLE);
	BIND_ENUM_CONSTANT(AGENT_MOVE);
	BIND_ENUM_CONSTANT(AGENT_BLOCKED);
	BIND_ENUM_CONSTANT(AGENT_YIELD);
	BIND_ENUM_CONSTANT(AGENT_HOLD);
	BIND_ENUM_CONSTANT(AGENT_LINK);
}
