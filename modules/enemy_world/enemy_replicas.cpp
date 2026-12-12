#include "enemy_replicas.h"

#include "core/config/engine.h"
#include "core/math/math_funcs.h"
#include "core/object/callable_mp.h"
#include "core/object/class_db.h"
#include "core/os/os.h"
#include "scene/3d/node_3d.h"
#include "scene/main/scene_tree.h"

#include <cstring>

// «Нет события» — SNAME (статический StringName на уровне файла создавался бы до StringName::setup)
#define NONE_EVENT SNAME("-")
// События неваляшки среди клипов тика (spec 2026-11-02-walker-ragdoll-design): начала падать, лежащий куклой встаёт
#define FALL_CLIP SNAME("@fall")
#define RISE_CLIP SNAME("@rise")

bool EnemyReplicas::_valid(int p_h) const {
	return p_h >= 0 && p_h < (int)reps.size() && reps[p_h].used;
}

void EnemyReplicas::set_views(const Ref<EnemyViews> &p_views) {
	views = p_views;
}

void EnemyReplicas::set_root(Node3D *p_root) {
	ERR_FAIL_NULL(p_root);
	spaces.clear();
	Space s;
	s.node_id = p_root->get_instance_id();
	spaces.push_back(s);
	_space_xforms();
}

int EnemyReplicas::space_add(Node3D *p_frame) {
	ERR_FAIL_NULL_V(p_frame, -1);
	ERR_FAIL_COND_V_MSG(spaces.is_empty(), -1, "EnemyReplicas: set_root first (space 0 — the map root).");
	Space s;
	s.node_id = p_frame->get_instance_id();
	s.frame = true;
	spaces.push_back(s);
	_space_xforms();
	SceneTree *st = SceneTree::get_singleton();
	const Callable post = callable_mp(this, &EnemyReplicas::_post_hits);
	if (st != nullptr && !st->is_connected(SNAME("physics_frame"), post)) {
		st->connect(SNAME("physics_frame"), post); // Перенос хит-тел шагом системы — в начале тика (EnemyHitRide)
	}
	return (int)spaces.size() - 1;
}

// Позы пространств этого тика: корень — global_transform, система — query_xform (как EnemyBodies::_space_xforms).
void EnemyReplicas::_space_xforms() {
	for (Space &s : spaces) {
		Object *o = ObjectDB::get_instance(s.node_id);
		if (s.frame) {
			s.xf = o ? (Transform3D)o->call(SNAME("query_xform")) : Transform3D();
		} else {
			Node3D *n = Object::cast_to<Node3D>(o);
			s.xf = n ? n->get_global_transform() : Transform3D();
		}
		s.inv = s.xf.affine_inverse();
	}
}

// Пространство; номер вне реестра — корабль (0), реестра нет — nullptr (мир).
const EnemyReplicas::Space *EnemyReplicas::_space(int p_space) const {
	if (spaces.is_empty()) {
		return nullptr;
	}
	return &spaces[p_space >= 0 && p_space < (int)spaces.size() ? p_space : 0];
}

// Поза пространства; номер вне реестра — корабль (0), реестра нет — мир.
Transform3D EnemyReplicas::_space_xf(int p_space) const {
	const Space *s = _space(p_space);
	return s ? s->xf : Transform3D();
}

int EnemyReplicas::replica_add(Node3D *p_body, int p_view, int p_net_id) {
	int h;
	if (!free_handles.is_empty()) {
		h = free_handles[free_handles.size() - 1];
		free_handles.resize(free_handles.size() - 1);
	} else {
		h = (int)reps.size();
		const uint32_t n = reps.size() + 1;
		reps.resize(n);
	}
	Replica &r = reps[h];
	r = Replica();
	r.used = true;
	r.body_id = p_body ? p_body->get_instance_id() : ObjectID();
	r.view = p_view;
	r.net_id = p_net_id;
	if (p_net_id >= 0) {
		by_net[p_net_id] = h;
	}
	return h;
}

void EnemyReplicas::replica_remove(int p_h) {
	ERR_FAIL_COND(!_valid(p_h));
	Replica &r = reps[p_h];
	if (r.net_id >= 0) {
		HashMap<int, int>::Iterator e = by_net.find(r.net_id);
		if (e && e->value == p_h) {
			by_net.remove(e);
		}
	}
	r = Replica();
	free_handles.push_back(p_h);
}

// Вставка по времени хоста; дубль времени — отброшен; сверх CAP — уходит самая ранняя (как WalkerRemote.feed).
void EnemyReplicas::_feed(Replica &r_r, double p_t_local, double p_t_host, const float *p_src) {
	int i = r_r.n;
	while (i > 0 && r_r.t_host[i - 1] > p_t_host) {
		i--;
	}
	if (i > 0 && r_r.t_host[i - 1] == p_t_host) {
		return;
	}
	if (r_r.n == CAP) {
		if (i == 0) {
			return; // Новая — самая ранняя: ушла бы сразу
		}
		memmove(r_r.t_local, r_r.t_local + 1, sizeof(double) * (i - 1));
		memmove(r_r.t_host, r_r.t_host + 1, sizeof(double) * (i - 1));
		memmove(r_r.d, r_r.d + F, sizeof(float) * F * (i - 1));
		i--;
	} else {
		memmove(r_r.t_local + i + 1, r_r.t_local + i, sizeof(double) * (r_r.n - i));
		memmove(r_r.t_host + i + 1, r_r.t_host + i, sizeof(double) * (r_r.n - i));
		memmove(r_r.d + (i + 1) * F, r_r.d + i * F, sizeof(float) * F * (r_r.n - i));
		r_r.n++;
	}
	r_r.t_local[i] = p_t_local;
	r_r.t_host[i] = p_t_host;
	memcpy(r_r.d + i * F, p_src, sizeof(float) * F);
}

void EnemyReplicas::feed(int p_h, double p_t_local, double p_t_host, const PackedFloat32Array &p_data, int p_at) {
	ERR_FAIL_COND(!_valid(p_h));
	ERR_FAIL_COND(p_at < 0 || p_at + F > p_data.size());
	_feed(reps[p_h], p_t_local, p_t_host, p_data.ptr() + p_at);
}

void EnemyReplicas::feed_snapshot(double p_t_local, double p_t_host, const PackedInt32Array &p_ids, const PackedFloat32Array &p_data) {
	ERR_FAIL_COND(p_data.size() < p_ids.size() * F);
	const float *src = p_data.ptr();
	for (int i = 0; i < p_ids.size(); i++) {
		HashMap<int, int>::ConstIterator e = by_net.find(p_ids[i]);
		if (e && _valid(e->value)) {
			_feed(reps[e->value], p_t_local, p_t_host, src + i * F);
		}
	}
}

void EnemyReplicas::queue_event(int p_h, double p_t_local, const StringName &p_clip) {
	ERR_FAIL_COND(!_valid(p_h));
	Replica &r = reps[p_h];
	uint32_t i = r.ev_t.size();
	while (i > 0 && r.ev_t[i - 1] > p_t_local) {
		i--;
	}
	r.ev_t.insert(i, p_t_local);
	r.ev_clip.insert(i, p_clip);
}

StringName EnemyReplicas::_pop_due(Replica &r_r, double p_seek) {
	if (r_r.ev_t.is_empty() || r_r.ev_t[0] > p_seek) {
		return NONE_EVENT;
	}
	const StringName clip = r_r.ev_clip[0];
	r_r.ev_t.remove_at(0);
	r_r.ev_clip.remove_at(0);
	return clip;
}

StringName EnemyReplicas::pop_due(int p_h, double p_seek) {
	ERR_FAIL_COND_V(!_valid(p_h), NONE_EVENT);
	return _pop_due(reps[p_h], p_seek);
}

// Первая точка не раньше seek; показ — у конца буфера, поиск с конца (как WalkerRemote._sample).
bool EnemyReplicas::_sample(Replica &r_r, const double *p_times, double p_seek) {
	const int n = r_r.n;
	if (n == 0) {
		return false;
	}
	int b = n;
	while (b > 0 && p_times[b - 1] >= p_seek) {
		b--;
	}
	if (b == 0) {
		_take(r_r, 0, 0, 0.0f);
	} else if (b == n) {
		_take(r_r, n - 1, n - 1, 0.0f);
	} else {
		const int a = b - 1;
		const double span = p_times[b] - p_times[a];
		_take(r_r, a, b, span > 0.0 ? (real_t)CLAMP((p_seek - p_times[a]) / span, 0.0, 1.0) : 1.0f);
	}
	return true;
}

// Соседние точки разных пространств — без смешения координат: позиция — у каждой своя (в мир — в тике, позой своего
// пространства), пространство выборки — ближайшей по времени точки.
void EnemyReplicas::_take(Replica &r_r, int p_a, int p_b, real_t p_f) {
	const float *a = r_r.d + p_a * F;
	const float *b = r_r.d + p_b * F;
	r_r.cross = a[6] != b[6];
	if (r_r.cross) {
		r_r.pos_a = Vector3(a[0], a[1], a[2]);
		r_r.pos_b = Vector3(b[0], b[1], b[2]);
		r_r.space_a = (int)a[6];
		r_r.space_b = (int)b[6];
		r_r.cross_f = p_f;
	}
	r_r.space = (int)(p_f < 0.5f ? a[6] : b[6]);
	r_r.pos = Vector3(Math::lerp(a[0], b[0], p_f), Math::lerp(a[1], b[1], p_f), Math::lerp(a[2], b[2], p_f));
	r_r.yaw = Math::lerp_angle(a[3], b[3], p_f);
	r_r.speed = Math::lerp(a[4], b[4], p_f);
	r_r.step_lag = Math::lerp(a[5], b[5], p_f);
	r_r.move = (int)(p_f < 0.5f ? a[7] : b[7]);
	r_r.pitch = Math::lerp(a[8], b[8], p_f);
}

bool EnemyReplicas::sample_local(int p_h, double p_seek) {
	ERR_FAIL_COND_V(!_valid(p_h), false);
	return _sample(reps[p_h], reps[p_h].t_local, p_seek);
}

bool EnemyReplicas::sample_host(int p_h, double p_t_host) {
	ERR_FAIL_COND_V(!_valid(p_h), false);
	return _sample(reps[p_h], reps[p_h].t_host, p_t_host);
}

int EnemyReplicas::replica_size(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), 0);
	return reps[p_h].n;
}

Vector3 EnemyReplicas::replica_pos(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), Vector3());
	return reps[p_h].pos;
}

real_t EnemyReplicas::replica_yaw(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), 0.0f);
	return reps[p_h].yaw;
}

int EnemyReplicas::replica_space(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), 0);
	return reps[p_h].space;
}

real_t EnemyReplicas::replica_speed(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), 0.0f);
	return reps[p_h].speed;
}

real_t EnemyReplicas::replica_step_lag(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), 0.0f);
	return reps[p_h].step_lag;
}

// Физ-тик копий: позы пространств этого тика; поза показа — в мир позой своего пространства — в тело; визуалу — в
// системе пространства (переход — в мире); наступившие события.
PackedInt32Array EnemyReplicas::tick(double p_seek) {
	const uint64_t t0 = OS::get_singleton()->get_ticks_usec();
	due_handles.clear();
	due_clips.clear();
	_space_xforms();
	const real_t dt = 1.0f / (real_t)MAX(1, Engine::get_singleton()->get_physics_ticks_per_second());
	for (uint32_t h = 0; h < reps.size(); h++) {
		Replica &r = reps[h];
		if (!r.used) {
			continue;
		}
		const uint8_t was = r.tumb.state;
		if (r.tumb.step(dt)) {
			r.tumb.log_state();
			if (r.tumb.state == EnemyTumbler::FALLING) {
				due_handles.push_back((int)h);
				due_clips.push_back(FALL_CLIP);
			} else if (r.ragdoll && r.tumb.state != EnemyTumbler::DOWN && (was == EnemyTumbler::FALLING || was == EnemyTumbler::DOWN)) {
				r.tumb.reset(); // Как у тела хоста: встаёт с места куклы
				due_handles.push_back((int)h);
				due_clips.push_back(RISE_CLIP);
			}
		}
		if (r.rig.is_valid()) {
			r.anim.step(**r.rig, dt, r.speed); // Скорость снимка прошлого тика
		}
		r.arms.step(dt);
		Node3D *body = r.body_id.is_valid() ? Object::cast_to<Node3D>(ObjectDB::get_instance(r.body_id)) : nullptr;
		const bool sampled = body != nullptr && _sample(r, r.t_local, p_seek);
		const Transform3D xf = _space_xf(r.space);
		Vector3 world = r.cross ? _space_xf(r.space_a).xform(r.pos_a).lerp(_space_xf(r.space_b).xform(r.pos_b), r.cross_f) : xf.xform(r.pos);
		if (sampled) {
			world += _yield(r, world, dt); // Поза копии — снимок плюс местная уступка своему игроку
			body->set_global_position(world);
		}
		if (sampled && !r.cross) { // Вход наклона — показанный ход копии за время показа (как у тела хоста — за тик)
			const Vector3 shown = r.pos + r.bo_off;
			if (r.lean_space != r.space) {
				r.anim.lean_input(0.0f, 0.0f);
				r.lean_from = shown;
				r.lean_seek = p_seek;
			} else if (p_seek - r.lean_seek > LEAN_SEEK_MIN) { // Время показа не ушло (тики кадра подряд) — вход прежний
				r.anim.lean_move(shown - r.lean_from, r.yaw, (real_t)(p_seek - r.lean_seek), r.lean_full);
				r.lean_from = shown;
				r.lean_seek = p_seek;
			}
			r.lean_space = r.space;
		} else {
			r.anim.lean_input(0.0f, 0.0f);
			r.lean_space = -1;
		}
		if (sampled && views.is_valid() && r.view >= 0) {
			const Basis yaw = r.tumb.basis() * Basis(Vector3(0.0f, 1.0f, 0.0f), r.yaw);
			const Vector3 sway = r.tumb.sway(); // Наклон — вокруг точки качания
			if (r.cross) {
				views->view_commit(r.view, Transform3D(xf.basis * yaw, world + xf.basis.xform(sway)), r.step_lag, -1);
			} else {
				views->view_commit(r.view, Transform3D(yaw, r.pos + r.bo_off + sway), r.step_lag, r.space);
			}
			const Quaternion tilt[EnemyRig::ARMS] = { r.arms.tilt(0), r.arms.tilt(1) };
			views->view_anim(r.view, r.anim, tilt);
		}
		const ObjectID ids[3] = { r.tumb.hit_id, r.arms.tumb[0].hit_id, r.arms.tumb[1].hit_id };
		const bool seen = body != nullptr && EnemyWake::interest(body->get_global_position() + xf.basis.get_column(1).normalized() * EnemyWake::CENTER_H, wake_points);
		if (r.wake.update(seen, !r.tumb.resting() || !r.arms.resting(), dt, ids, 3) && body != nullptr) {
			r.tumb.place(_tumble_base(r, body), r.yaw); // Поза хит-тела — как у модели (наклон × взгляд)
			if (r.rig.is_valid()) { // Корень аватара — как его покажет кадр при доле 1
				const Basis b = xf.basis * r.tumb.basis() * Basis(Vector3(0.0f, 1.0f, 0.0f), r.yaw);
				const Vector3 at = body->get_global_position() + xf.basis.xform(r.tumb.sway());
				r.arms.place(**r.rig, r.anim, Transform3D(b, at - b.get_column(1).normalized() * r.step_lag));
			}
		}
		StringName e = _pop_due(r, p_seek);
		while (e != NONE_EVENT) {
			due_handles.push_back((int)h);
			due_clips.push_back(e);
			e = _pop_due(r, p_seek);
		}
	}
	last_tick_usec = OS::get_singleton()->get_ticks_usec() - t0;
	if (spaces.size() > 1) {
		callable_mp(this, &EnemyReplicas::_ride_hits).call_deferred(); // Позы хит-тел этого тика уже поставлены
	}
	return due_handles;
}

// Местная уступка своему игроку (заголовок): добавка этого тика (мир) к позе снимка p_world. Расчёт — в системе
// пространства копии (как толпа хоста — в системе своего пространства), горизонталь — её XZ.
Vector3 EnemyReplicas::_yield(Replica &r_r, const Vector3 &p_world, real_t p_dt) {
	const Space *sp = _space(r_r.space);
	const Transform3D inv = sp ? sp->inv : Transform3D();
	const Vector3 base = inv.xform(p_world); // Снимок в системе пространства копии
	if (r_r.bo_space != r_r.space) { // Пространство сменилось: добавка — через мир в горизонталь нового; шага снимка нет
		if (r_r.bo_space >= 0) {
			r_r.bo_off = inv.basis.xform(_space_xf(r_r.bo_space).basis.xform(r_r.bo_off));
			r_r.bo_off.y = 0.0f;
		}
		r_r.bo_prev = base;
		r_r.bo_space = r_r.space;
	}
	const Vector3 prev = r_r.bo_prev;
	r_r.bo_prev = base;
	Vector3 step = base - prev;
	step.y = 0.0f;
	const int n = prio_points.size();
	if (step.length_squared() > YIELD_JUMP * YIELD_JUMP || (n == 0 && r_r.bo_off.is_zero_approx())) {
		r_r.bo_off = Vector3(); // Скачок снимка — добавка снята; нет ни точек, ни добавки — копия в позе снимка
		return Vector3();
	}
	prio_local.resize(n);
	Vector4 *pl = prio_local.ptrw();
	for (int i = 0; i < n; i++) {
		const Vector4 &p = prio_points[i];
		const Vector3 q = inv.xform(Vector3(p.x, p.y, p.z));
		pl[i] = Vector4(q.x, q.y, q.z, p.w);
	}
	const Vector3 c = prev + r_r.bo_off; // Копия на начало тика
	Vector3 own = step; // Свой шаг копии — шаг снимка …
	const real_t ol = r_r.bo_off.length();
	if (ol > 1e-6f) { // … без догона (ход снимка к копии по добавке — съедает её) и со сходом остатка сверх догона
		const Vector3 oh = r_r.bo_off / ol;
		const real_t caught = CLAMP(step.dot(oh), (real_t)0.0f, ol);
		const real_t relax = MIN(ol * MIN(p_dt / YIELD_RELAX_S, (real_t)1.0f), r_r.bo.speed * p_dt);
		own -= oh * (caught + CLAMP(relax - caught, (real_t)0.0f, ol - caught));
	}
	bool pressed = false;
	const Vector3 next = c + r_r.bo.clip_toward(c, own, prio_local) + r_r.bo.velocity(c, prio_local, pressed) * p_dt;
	r_r.bo_off = next - base;
	r_r.bo_off.y = 0.0f;
	return (sp ? sp->xf.basis : Basis()).xform(r_r.bo_off);
}

// Основание неваляшки (мир): базис системы копии (подвижная — её поза, корабль — мир, как у тела хоста) в точке качания
// (над точкой тела).
Transform3D EnemyReplicas::_tumble_base(const Replica &p_r, Node3D *p_body) const {
	const bool frame = p_r.space > 0 && p_r.space < (int)spaces.size() && spaces[p_r.space].frame;
	const Basis fb = frame ? spaces[p_r.space].xf.basis : Basis();
	return Transform3D(fb, p_body->get_global_position() + fb.xform(p_r.tumb.pivot()));
}

void EnemyReplicas::replica_set_knockdown(int p_h, real_t p_pivot_height, real_t p_knock_time) {
	ERR_FAIL_COND(!_valid(p_h));
	EnemyTumbler &t = reps[p_h].tumb;
	t.pivot_h = MAX(p_pivot_height, 0.0f);
	t.knock_time = MAX(p_knock_time, 0.0f);
}

void EnemyReplicas::replica_set_tumbler(int p_h, Node3D *p_hit_body, real_t p_inertia, real_t p_frequency, real_t p_damping, real_t p_fall_angle, real_t p_down_angle, real_t p_height, real_t p_down_time, real_t p_rise_time, real_t p_stagger_angle, real_t p_knockback) {
	ERR_FAIL_COND(!_valid(p_h));
	EnemyTumbler &t = reps[p_h].tumb;
	t.hit_id = p_hit_body ? p_hit_body->get_instance_id() : ObjectID();
	t.inertia = p_inertia;
	t.frequency = p_frequency;
	t.damping = p_damping;
	t.fall_angle = p_fall_angle;
	t.down_angle = p_down_angle;
	t.height = p_height;
	t.down_time = p_down_time;
	t.rise_time = p_rise_time;
	t.stagger_angle = p_stagger_angle;
	t.knockback = p_knockback;
}

void EnemyReplicas::replica_push(int p_h, const Vector3 &p_r, const Vector3 &p_j) {
	ERR_FAIL_COND(!_valid(p_h));
	reps[p_h].tumb.push(p_r, p_j);
}

bool EnemyReplicas::replica_knock(int p_h) {
	ERR_FAIL_COND_V(!_valid(p_h), false);
	return reps[p_h].tumb.knock();
}

Transform3D EnemyReplicas::replica_tumble_base(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), Transform3D());
	const Replica &r = reps[p_h];
	Node3D *body = Object::cast_to<Node3D>(ObjectDB::get_instance(r.body_id));
	ERR_FAIL_NULL_V(body, Transform3D());
	return _tumble_base(r, body);
}

Vector3 EnemyReplicas::replica_tumble_spin(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), Vector3());
	return reps[p_h].tumb.spin;
}

Vector3 EnemyReplicas::replica_tilt(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), Vector3());
	return reps[p_h].tumb.tilt;
}

void EnemyReplicas::replica_set_rig(int p_h, const Ref<EnemyRig> &p_rig, Node3D *p_arm_l, Node3D *p_arm_r) {
	ERR_FAIL_COND(!_valid(p_h));
	ERR_FAIL_COND(p_rig.is_null() || !p_rig->is_built());
	Replica &r = reps[p_h];
	r.rig = p_rig;
	r.anim = EnemyAnim();
	r.arms.setup(0, p_arm_l, **p_rig);
	r.arms.setup(1, p_arm_r, **p_rig);
}

void EnemyReplicas::replica_play(int p_h, const StringName &p_clip) {
	ERR_FAIL_COND(!_valid(p_h));
	Replica &r = reps[p_h];
	ERR_FAIL_COND(r.rig.is_null());
	const int c = r.rig->clip_find(p_clip);
	ERR_FAIL_COND_MSG(c < 0, vformat("EnemyReplicas: no clip %s.", p_clip));
	r.anim.request(c);
}

bool EnemyReplicas::replica_acting(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), false);
	return reps[p_h].anim.busy();
}

void EnemyReplicas::replica_set_arm_tumbler(int p_h, int p_side, real_t p_inertia, real_t p_frequency, real_t p_damping, real_t p_limit) {
	ERR_FAIL_COND(!_valid(p_h));
	ERR_FAIL_INDEX(p_side, EnemyRig::ARMS);
	EnemyTumbler &t = reps[p_h].arms.tumb[p_side];
	t.inertia = p_inertia;
	t.frequency = p_frequency;
	t.damping = p_damping;
	t.fall_angle = p_limit;
}

void EnemyReplicas::replica_arm_push(int p_h, int p_side, const Vector3 &p_r, const Vector3 &p_j) {
	ERR_FAIL_COND(!_valid(p_h));
	ERR_FAIL_INDEX(p_side, EnemyRig::ARMS);
	reps[p_h].arms.tumb[p_side].push(p_r, p_j);
}

Transform3D EnemyReplicas::replica_arm_base(int p_h, int p_side) const {
	ERR_FAIL_COND_V(!_valid(p_h), Transform3D());
	ERR_FAIL_INDEX_V(p_side, EnemyRig::ARMS, Transform3D());
	return reps[p_h].arms.base[p_side];
}

Vector3 EnemyReplicas::replica_arm_spin(int p_h, int p_side) const {
	ERR_FAIL_COND_V(!_valid(p_h), Vector3());
	ERR_FAIL_INDEX_V(p_side, EnemyRig::ARMS, Vector3());
	return reps[p_h].arms.tumb[p_side].spin;
}

Vector3 EnemyReplicas::replica_arm_tilt(int p_h, int p_side) const {
	ERR_FAIL_COND_V(!_valid(p_h), Vector3());
	ERR_FAIL_INDEX_V(p_side, EnemyRig::ARMS, Vector3());
	return reps[p_h].arms.tumb[p_side].tilt;
}

void EnemyReplicas::_ride_hits() {
	for (uint32_t i = 1; i < spaces.size(); i++) {
		Object *o = spaces[i].frame ? ObjectDB::get_instance(spaces[i].node_id) : nullptr;
		if (o != nullptr) {
			o->call(SNAME("ride"), callable_mp(this, &EnemyReplicas::_carry_hits).bind((int)i));
		}
	}
}

void EnemyReplicas::_carry_hits(const Transform3D &p_step, int p_space) {
	const uint64_t now = Engine::get_singleton()->get_physics_frames();
	for (Replica &r : reps) {
		if (!r.used || r.space != p_space) {
			continue;
		}
		const ObjectID ids[EnemyHitRide::COUNT] = { r.tumb.hit_id, r.arms.tumb[0].hit_id, r.arms.tumb[1].hit_id };
		r.hit_ride.record(ids, now, p_step);
	}
}

void EnemyReplicas::_post_hits() {
	for (Replica &r : reps) {
		r.hit_ride.apply();
	}
}

int EnemyReplicas::replica_wake_state(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), EnemyWake::SLEEP);
	return reps[p_h].wake.state;
}

int EnemyReplicas::replica_tumble_state(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), EnemyTumbler::STAND);
	return reps[p_h].tumb.state;
}

void EnemyReplicas::replica_set_ragdoll(int p_h, bool p_on) {
	ERR_FAIL_COND(!_valid(p_h));
	reps[p_h].ragdoll = p_on;
}

void EnemyReplicas::replica_set_backoff(int p_h, real_t p_radius, real_t p_gap, real_t p_gain, real_t p_speed) {
	ERR_FAIL_COND(!_valid(p_h));
	EnemyBackoff &c = reps[p_h].bo;
	c.radius = MAX(p_radius, (real_t)0.0f);
	c.gap = MAX(p_gap, (real_t)0.0f);
	c.gain = MAX(p_gain, (real_t)0.0f);
	c.speed = MAX(p_speed, (real_t)0.0f);
}

Vector3 EnemyReplicas::replica_backoff(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), Vector3());
	return reps[p_h].bo_off;
}

void EnemyReplicas::replica_set_lean(int p_h, real_t p_full_speed) {
	ERR_FAIL_COND(!_valid(p_h));
	reps[p_h].lean_full = MAX(p_full_speed, (real_t)0.0f);
}

Vector4 EnemyReplicas::replica_lean(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), Vector4());
	const EnemyAnim &a = reps[p_h].anim;
	return Vector4(a.lean.x, a.lean.y, a.lean_vel.x, a.lean_vel.y);
}

int EnemyReplicas::replica_move(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), 0);
	return reps[p_h].move;
}

real_t EnemyReplicas::replica_pitch(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), 0.0f);
	return reps[p_h].pitch;
}

Vector3 EnemyReplicas::replica_aim(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), Vector3(0.0f, 0.0f, -1.0f));
	const Replica &r = reps[p_h];
	const Basis b = _space_xf(r.space).basis * Basis(Vector3(0.0f, 1.0f, 0.0f), r.yaw) * Basis(Vector3(1.0f, 0.0f, 0.0f), r.pitch);
	return b.xform(Vector3(0.0f, 0.0f, -1.0f));
}

int EnemyReplicas::get_replica_count() const {
	return (int)(reps.size() - free_handles.size());
}

void EnemyReplicas::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_views", "views"), &EnemyReplicas::set_views);
	ClassDB::bind_method(D_METHOD("set_root", "root"), &EnemyReplicas::set_root);
	ClassDB::bind_method(D_METHOD("space_add", "frame"), &EnemyReplicas::space_add);
	ClassDB::bind_method(D_METHOD("get_space_count"), &EnemyReplicas::get_space_count);
	ClassDB::bind_method(D_METHOD("replica_space", "handle"), &EnemyReplicas::replica_space);
	ClassDB::bind_method(D_METHOD("replica_add", "body", "view", "net_id"), &EnemyReplicas::replica_add);
	ClassDB::bind_method(D_METHOD("replica_remove", "handle"), &EnemyReplicas::replica_remove);
	ClassDB::bind_method(D_METHOD("feed", "handle", "t_local", "t_host", "data", "at"), &EnemyReplicas::feed);
	ClassDB::bind_method(D_METHOD("feed_snapshot", "t_local", "t_host", "ids", "data"), &EnemyReplicas::feed_snapshot);
	ClassDB::bind_method(D_METHOD("queue_event", "handle", "t_local", "clip"), &EnemyReplicas::queue_event);
	ClassDB::bind_method(D_METHOD("pop_due", "handle", "seek"), &EnemyReplicas::pop_due);
	ClassDB::bind_method(D_METHOD("sample_local", "handle", "seek"), &EnemyReplicas::sample_local);
	ClassDB::bind_method(D_METHOD("sample_host", "handle", "t_host"), &EnemyReplicas::sample_host);
	ClassDB::bind_method(D_METHOD("replica_size", "handle"), &EnemyReplicas::replica_size);
	ClassDB::bind_method(D_METHOD("replica_pos", "handle"), &EnemyReplicas::replica_pos);
	ClassDB::bind_method(D_METHOD("replica_yaw", "handle"), &EnemyReplicas::replica_yaw);
	ClassDB::bind_method(D_METHOD("replica_speed", "handle"), &EnemyReplicas::replica_speed);
	ClassDB::bind_method(D_METHOD("replica_step_lag", "handle"), &EnemyReplicas::replica_step_lag);
	ClassDB::bind_method(D_METHOD("replica_move", "handle"), &EnemyReplicas::replica_move);
	ClassDB::bind_method(D_METHOD("replica_pitch", "handle"), &EnemyReplicas::replica_pitch);
	ClassDB::bind_method(D_METHOD("replica_aim", "handle"), &EnemyReplicas::replica_aim);
	ClassDB::bind_method(D_METHOD("tick", "seek"), &EnemyReplicas::tick);
	ClassDB::bind_method(D_METHOD("replica_set_tumbler", "handle", "hit_body", "inertia", "frequency", "damping", "fall_angle", "down_angle", "height", "down_time", "rise_time", "stagger_angle", "knockback"), &EnemyReplicas::replica_set_tumbler);
	ClassDB::bind_method(D_METHOD("replica_push", "handle", "arm", "impulse"), &EnemyReplicas::replica_push);
	ClassDB::bind_method(D_METHOD("replica_knock", "handle"), &EnemyReplicas::replica_knock);
	ClassDB::bind_method(D_METHOD("replica_set_knockdown", "handle", "pivot_height", "knock_time"), &EnemyReplicas::replica_set_knockdown);
	ClassDB::bind_method(D_METHOD("replica_tumble_base", "handle"), &EnemyReplicas::replica_tumble_base);
	ClassDB::bind_method(D_METHOD("replica_tumble_spin", "handle"), &EnemyReplicas::replica_tumble_spin);
	ClassDB::bind_method(D_METHOD("replica_tilt", "handle"), &EnemyReplicas::replica_tilt);
	ClassDB::bind_method(D_METHOD("replica_tumble_state", "handle"), &EnemyReplicas::replica_tumble_state);
	ClassDB::bind_method(D_METHOD("replica_set_ragdoll", "handle", "on"), &EnemyReplicas::replica_set_ragdoll);
	ClassDB::bind_method(D_METHOD("replica_set_rig", "handle", "rig", "arm_l", "arm_r"), &EnemyReplicas::replica_set_rig);
	ClassDB::bind_method(D_METHOD("replica_play", "handle", "clip"), &EnemyReplicas::replica_play);
	ClassDB::bind_method(D_METHOD("replica_acting", "handle"), &EnemyReplicas::replica_acting);
	ClassDB::bind_method(D_METHOD("replica_set_arm_tumbler", "handle", "side", "inertia", "frequency", "damping", "limit"), &EnemyReplicas::replica_set_arm_tumbler);
	ClassDB::bind_method(D_METHOD("replica_arm_push", "handle", "side", "r", "j"), &EnemyReplicas::replica_arm_push);
	ClassDB::bind_method(D_METHOD("replica_arm_base", "handle", "side"), &EnemyReplicas::replica_arm_base);
	ClassDB::bind_method(D_METHOD("replica_arm_spin", "handle", "side"), &EnemyReplicas::replica_arm_spin);
	ClassDB::bind_method(D_METHOD("replica_arm_tilt", "handle", "side"), &EnemyReplicas::replica_arm_tilt);
	ClassDB::bind_method(D_METHOD("set_wake_points", "points"), &EnemyReplicas::set_wake_points);
	ClassDB::bind_method(D_METHOD("replica_wake_state", "handle"), &EnemyReplicas::replica_wake_state);
	ClassDB::bind_method(D_METHOD("set_priority_points", "points"), &EnemyReplicas::set_priority_points);
	ClassDB::bind_method(D_METHOD("replica_set_backoff", "handle", "radius", "gap", "gain", "speed"), &EnemyReplicas::replica_set_backoff);
	ClassDB::bind_method(D_METHOD("replica_backoff", "handle"), &EnemyReplicas::replica_backoff);
	ClassDB::bind_method(D_METHOD("replica_set_lean", "handle", "full_speed"), &EnemyReplicas::replica_set_lean);
	ClassDB::bind_method(D_METHOD("replica_lean", "handle"), &EnemyReplicas::replica_lean);
	ClassDB::bind_method(D_METHOD("get_due_clips"), &EnemyReplicas::get_due_clips);
	ClassDB::bind_method(D_METHOD("get_replica_count"), &EnemyReplicas::get_replica_count);
	ClassDB::bind_method(D_METHOD("get_last_tick_usec"), &EnemyReplicas::get_last_tick_usec);

	BIND_CONSTANT(CAP);
	BIND_CONSTANT(F);
}
