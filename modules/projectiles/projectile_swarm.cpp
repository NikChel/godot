#include "projectile_swarm.h"

#include "core/object/class_db.h"
#include "scene/3d/node_3d.h"

ProjectileSwarm::ProjectileSwarm() {
	spaces.push_back(Space()); // Мир
	contact_steps.push_back(0.01);
	contact_steps.push_back(0.04);
}

ProjectileSwarm::~ProjectileSwarm() {
	PhysicsServer3D *ps = PhysicsServer3D::get_singleton();
	if (ps == nullptr) {
		return;
	}
	for (const KeyValue<real_t, RID> &kv : spheres) {
		ps->free_rid(kv.value);
	}
}

RID ProjectileSwarm::_sphere(real_t p_radius) {
	const RID *found = spheres.getptr(p_radius);
	if (found) {
		return *found;
	}
	PhysicsServer3D *ps = PhysicsServer3D::get_singleton();
	const RID rid = ps->sphere_shape_create();
	ps->shape_set_data(rid, p_radius); // Как SphereShape3D::_update_shape
	spheres.insert(p_radius, rid);
	return rid;
}

int ProjectileSwarm::space_add(Node3D *p_frame, const TypedArray<RID> &p_solids, const Vector4 &p_bound) {
	ERR_FAIL_NULL_V(p_frame, -1);
	Space s;
	s.node_id = p_frame->get_instance_id();
	for (int i = 0; i < p_solids.size(); i++) {
		const RID rid = p_solids[i];
		s.solids.push_back(rid);
	}
	s.bound_c = Vector3(p_bound.x, p_bound.y, p_bound.z);
	s.bound_r = p_bound.w;
	spaces.push_back(s);
	spaces[spaces.size() - 1].xf = _query((int)spaces.size() - 1);
	spaces[spaces.size() - 1].prev = spaces[spaces.size() - 1].xf;
	solids_ver++;
	return (int)spaces.size() - 1;
}

// Поза запросов пространства сейчас (одна и та же до и после commit системы в тике — AGENTS §2.5); мир — единичная.
Transform3D ProjectileSwarm::_query(int p_space) const {
	if (p_space <= 0 || p_space >= (int)spaces.size()) {
		return Transform3D();
	}
	Object *o = ObjectDB::get_instance(spaces[p_space].node_id);
	return o ? (Transform3D)o->call(SNAME("query_xform")) : Transform3D();
}

// Шаг роя: позы запросов систем этого тика, прошлые — в prev (свип относительно системы).
void ProjectileSwarm::_step_spaces() {
	for (uint32_t i = 1; i < spaces.size(); i++) {
		Space &sp = spaces[i];
		sp.alive = ObjectDB::get_instance(sp.node_id) != nullptr;
		const Transform3D q = _query((int)i);
		sp.prev = sp.stepped ? sp.xf : q;
		sp.xf = q;
		sp.moved = q * sp.prev.affine_inverse();
		sp.stepped = true;
	}
}

int ProjectileSwarm::_find(int64_t p_key) const {
	for (uint32_t i = 0; i < shots.size(); i++) {
		if (shots[i].key == p_key) {
			return (int)i;
		}
	}
	return -1;
}

void ProjectileSwarm::setup(int p_mask, const PackedFloat64Array &p_contact_steps, int p_max_live, double p_keep_s) {
	mask = (uint32_t)p_mask;
	contact_steps.clear();
	for (int i = 0; i < p_contact_steps.size(); i++) {
		contact_steps.push_back((real_t)p_contact_steps[i]);
	}
	max_live = MAX(1, p_max_live);
	keep_s = p_keep_s;
}

int64_t ProjectileSwarm::add(bool p_auth, int64_t p_born_tick, double p_t0_local, const Vector3 &p_p0,
		const Vector3 &p_v0, double p_gravity, real_t p_radius, double p_life, const TypedArray<RID> &p_exclude,
		double p_wake_extra, int p_view_type, int p_space) {
	if ((int)shots.size() >= max_live) {
		removed_ev.push_back(shots[0].key);
		shots.remove_at(0);
	}
	Shot s;
	s.key = next_key++;
	s.space = p_space > 0 && p_space < (int)spaces.size() ? p_space : 0;
	s.auth = p_auth;
	s.born_tick = p_born_tick;
	s.t0_local = p_t0_local;
	s.p0 = p_p0;
	s.v0 = p_v0;
	s.gravity = p_gravity;
	s.radius = p_radius;
	s.life = p_life;
	s.wake_extra = p_wake_extra;
	s.view_type = p_view_type;
	s.hit_space = s.space;
	s.shown = _query(s.space).xform(p_p0);
	s.q.shape_rid = _sphere(p_radius);
	s.q.collision_mask = mask;
	for (int i = 0; i < p_exclude.size(); i++) {
		const RID rid = p_exclude[i];
		s.own_ex.push_back(rid);
	}
	_shot_exclude(s);
	shots.push_back(s);
	return s.key;
}

void ProjectileSwarm::stop(int64_t p_key, double p_age, const Vector3 &p_point, const Vector3 &p_normal) {
	const int i = _find(p_key);
	if (i < 0) {
		return;
	}
	Shot &s = shots[i];
	if (s.auth || p_age > s.stop_age) {
		return; // Свой решает сам; позже своей остановки — не берётся
	}
	s.stop_age = p_age;
	// Пройдено до остановки владельца: показ доходит до точки касания, даже если свип реплики до неё ещё не дошёл
	// (остановка от стрелка раньше свипа — снаряд не замирает перед целью).
	s.swept_age = p_age;
	s.has_impact = true;
	s.hit_point = p_point;
	s.hit_normal = p_normal;
	s.hit_space = s.space;
	s.hit_local = _query(s.space).affine_inverse().xform(p_point);
	stopped_ev.push_back(s.key);
}

void ProjectileSwarm::step(const Ref<World3D> &p_world, int64_t p_tick, int p_tps, double p_net_now) {
	ERR_FAIL_COND(p_world.is_null());
	PhysicsDirectSpaceState3D *space = p_world->get_direct_space_state();
	ERR_FAIL_NULL(space);
	const double tps = (double)MAX(1, p_tps);
	_step_spaces();
	uint32_t i = 0;
	while (i < shots.size()) {
		Shot &s = shots[i];
		const double age = s.auth ? double(p_tick - s.born_tick) / tps : p_net_now - s.t0_local;
		if (!s.stopped()) {
			_advance(space, s, MIN(age, s.life));
			if (!s.stopped() && age >= s.life) {
				s.stop_age = s.life;
				stopped_ev.push_back(s.key);
			}
		}
		if (s.stopped() && age - s.stop_age > keep_s) {
			removed_ev.push_back(s.key);
			shots.remove_at(i);
			continue;
		}
		i++;
	}
}

// Свип тика (заголовок): в своём пространстве — оба конца в его позе запросов этого тика (снаряд едет с системой); тела
// чужих подвижных систем — свипом относительно каждой (_sweep_frames). Остановка — ближайшее по времени касание.
void ProjectileSwarm::_advance(PhysicsDirectSpaceState3D *p_space, Shot &p_s, double p_age) {
	if (p_age <= p_s.swept_age) {
		return;
	}
	if (p_s.ex_ver != solids_ver) {
		_shot_exclude(p_s);
	}
	const double a0 = p_s.swept_age;
	const Space &own = spaces[p_s.space];
	const Vector3 from = own.xf.xform(p_s.pos_at(a0));
	const Vector3 to = own.xf.xform(p_s.pos_at(p_age));
	const Vector3 motion = to - from;
	p_s.q.transform = Transform3D(Basis(), from);
	p_s.q.motion = motion;
	real_t safe = 1.0;
	real_t unsafe = 1.0;
	if (!p_space->cast_motion(p_s.q, safe, unsafe)) {
		unsafe = 1.0;
	}
	FrameHit fh;
	// Точка прошлого шага в мире: в позе запросов своего пространства на том шаге
	const bool by_frame = _sweep_frames(p_space, p_s, own.prev.xform(p_s.pos_at(a0)), to, MIN(unsafe, (real_t)1.0), fh);
	if (!by_frame && unsafe >= 1.0) {
		p_s.swept_age = p_age;
		return;
	}
	const real_t u = by_frame ? fh.u : unsafe;
	const double age_hit = a0 + (p_age - a0) * (double)u;
	p_s.swept_age = age_hit;
	p_s.stop_age = age_hit;
	p_s.has_impact = true;
	PhysicsDirectSpaceState3D::ShapeRestInfo sri;
	bool touched = true;
	Vector3 at;
	if (by_frame) {
		sri = fh.info;
		at = fh.at;
		p_s.hit_space = fh.space;
	} else {
		at = from + motion * unsafe;
		const Vector3 dir = motion.normalized();
		touched = _contact(p_space, p_s.q, at, dir, sri);
		if (!touched) {
			sri.normal = -dir;
		}
		p_s.hit_space = p_s.space;
	}
	p_s.hit_normal = sri.normal;
	// Точка касания — на поверхности под центром сферы: point из rest_info в форке — центр формы минус глубина
	// проникновения (внутри сферы), берётся только нормаль.
	p_s.hit_point = at - p_s.hit_normal * p_s.radius;
	p_s.hit_local = spaces[p_s.hit_space].xf.affine_inverse().xform(p_s.hit_point);
	p_s.info = Dictionary();
	if (p_s.auth && touched) {
		Dictionary d;
		d["point"] = sri.point;
		d["normal"] = sri.normal;
		d["rid"] = sri.rid;
		d["collider_id"] = sri.collider_id;
		d["shape"] = sri.shape;
		d["linear_velocity"] = sri.linear_velocity;
		p_s.info = d;
	}
	stopped_ev.push_back(p_s.key);
}

// Коллайдер в точке касания: форма сдвигается чуть за касание по ходу (касание без проникновения overlap не видит).
bool ProjectileSwarm::_contact(PhysicsDirectSpaceState3D *p_space, PhysicsDirectSpaceState3D::ShapeParameters &p_q,
		const Vector3 &p_at, const Vector3 &p_dir, PhysicsDirectSpaceState3D::ShapeRestInfo &r_info) {
	p_q.motion = Vector3();
	for (const real_t step : contact_steps) {
		p_q.transform = Transform3D(Basis(), p_at + p_dir * step);
		if (p_space->rest_info(p_q, &r_info)) {
			return true;
		}
	}
	return false;
}

PackedInt64Array ProjectileSwarm::events_stopped() {
	PackedInt64Array out = stopped_ev;
	stopped_ev.clear();
	return out;
}

PackedInt64Array ProjectileSwarm::events_removed() {
	PackedInt64Array out = removed_ev;
	removed_ev.clear();
	return out;
}

Dictionary ProjectileSwarm::state(int64_t p_key) const {
	Dictionary d;
	const int i = _find(p_key);
	if (i < 0) {
		return d;
	}
	const Shot &s = shots[i];
	d["swept_age"] = s.swept_age;
	d["stop_age"] = s.stop_age;
	d["has_impact"] = s.has_impact;
	d["hit_point"] = s.hit_point;
	d["hit_normal"] = s.hit_normal;
	d["hit_space"] = s.hit_space;
	d["hit_local"] = s.hit_local;
	d["info"] = s.info;
	return d;
}

// Точки интереса сна врагов (EnemyWakePoints): свои летящие — позиция на swept_age, радиус — путь за lead плюс
// размах хит-форм shot_r плюс сплеш рецепта.
PackedVector4Array ProjectileSwarm::append_wake(const PackedVector4Array &p_points, double p_lead, double p_shot_r) {
	PackedVector4Array out = p_points;
	LocalVector<Transform3D> xf;
	xf.resize(spaces.size());
	for (uint32_t i = 0; i < spaces.size(); i++) {
		xf[i] = _query((int)i);
	}
	for (const Shot &s : shots) {
		if (!s.auth || s.stopped()) {
			continue;
		}
		const Vector3 at = xf[s.space].xform(s.pos_at(s.swept_age));
		const double r = (double)s.vel_at(s.swept_age).length() * p_lead + p_shot_r + s.wake_extra;
		out.push_back(Vector4(at.x, at.y, at.z, (real_t)r));
	}
	return out;
}

void ProjectileSwarm::_bind_methods() {
	ClassDB::bind_method(D_METHOD("setup", "mask", "contact_steps", "max_live", "keep_s"), &ProjectileSwarm::setup);
	ClassDB::bind_method(D_METHOD("add", "auth", "born_tick", "t0_local", "p0", "v0", "gravity", "radius", "life",
								 "exclude", "wake_extra", "view_type", "space"),
			&ProjectileSwarm::add, DEFVAL(0));
	ClassDB::bind_method(D_METHOD("space_add", "frame", "solids", "bound"), &ProjectileSwarm::space_add,
			DEFVAL(TypedArray<RID>()), DEFVAL(Vector4(0, 0, 0, -1)));
	ClassDB::bind_method(D_METHOD("get_space_count"), &ProjectileSwarm::get_space_count);
	ClassDB::bind_method(D_METHOD("stop", "key", "age", "point", "normal"), &ProjectileSwarm::stop);
	ClassDB::bind_method(D_METHOD("step", "world", "tick", "tps", "net_now"), &ProjectileSwarm::step);
	ClassDB::bind_method(D_METHOD("events_stopped"), &ProjectileSwarm::events_stopped);
	ClassDB::bind_method(D_METHOD("events_removed"), &ProjectileSwarm::events_removed);
	ClassDB::bind_method(D_METHOD("state", "key"), &ProjectileSwarm::state);
	ClassDB::bind_method(D_METHOD("append_wake", "points", "lead", "shot_r"), &ProjectileSwarm::append_wake);
	ClassDB::bind_method(D_METHOD("count"), &ProjectileSwarm::count);
}
