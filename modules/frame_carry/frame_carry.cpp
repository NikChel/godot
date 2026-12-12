#include "frame_carry.h"

#include "core/config/engine.h"
#include "core/math/math_funcs.h"
#include "core/object/callable_mp.h"
#include "core/object/class_db.h"
#include "core/string/print_string.h"
#include "scene/3d/physics/rigid_body_3d.h"
#include "scene/main/scene_tree.h"
#include "servers/physics_3d/physics_server_3d.h"

RigidBody3D *FrameCarry::_body(ObjectID p_id) {
	return Object::cast_to<RigidBody3D>(ObjectDB::get_instance(p_id));
}

// Динамическое тело в дереве (кинематику — держимое, кобуру, зеркала сети — ведут её писатели).
bool FrameCarry::_dynamic(const RigidBody3D *p_rb) {
	if (p_rb == nullptr || !p_rb->is_inside_tree() || p_rb->is_freeze_enabled()) {
		return false;
	}
	const PhysicsServer3D::BodyMode m = PhysicsServer3D::get_singleton()->body_get_mode(p_rb->get_rid());
	return m == PhysicsServer3D::BODY_MODE_RIGID || m == PhysicsServer3D::BODY_MODE_RIGID_LINEAR;
}

int FrameCarry::_rider(ObjectID p_id) const {
	const uint32_t *i = rider_at.getptr(p_id);
	return i ? (int)*i : -1;
}

void FrameCarry::_erase(uint32_t p_i) {
	const ObjectID id = riders[p_i].body;
	const uint32_t last = riders.size() - 1;
	if (p_i != last) {
		riders[p_i] = riders[last];
		rider_at[riders[p_i].body] = p_i;
	}
	riders.resize(last);
	rider_at.erase(id);
}

// Тело в зоне zi подвижной системы (−1 — вне пространств) на этом тике.
void FrameCarry::_place(RigidBody3D *p_rb, int p_zi, uint64_t p_t) {
	PhysicsServer3D *ps = PhysicsServer3D::get_singleton();
	const ObjectID id = p_rb->get_instance_id();
	int ri = _rider(id);
	const ObjectID fr = p_zi >= 0 ? spaces.frames[spaces.zones[p_zi].frame].id : ObjectID();
	if (ri >= 0 && riders[ri].frame != fr) {
		if (_dynamic(p_rb)) {
			const int fi = spaces.frame(riders[ri].frame);
			if (fi >= 0) {
				_carry(riders[ri], spaces.frames[fi].step, spaces.frames[fi]); // вышло: шаг этого тика ещё с системой
			}
			riders[ri].carried = false;
		}
		_restore(riders[ri]);
		_erase(ri);
		ri = -1;
	}
	if (fr.is_null()) {
		if (_dynamic(p_rb)) {
			free_seen[id] = p_t;
		}
		return;
	}
	if (ri < 0) {
		Rider r;
		r.body = id;
		r.rid = p_rb->get_rid();
		r.frame = fr;
		PhysicsDirectBodyState3D *st = ps->body_get_direct_state(r.rid);
		r.com_l = st ? st->get_center_of_mass_local() : Vector3();
		const uint64_t *f = free_seen.getptr(id);
		r.entering = f != nullptr && *f + 1 == p_t; // вошло свободным телом корабля; иначе стало свободным внутри
		ri = (int)riders.size();
		riders.push_back(r);
		rider_at.insert(id, (uint32_t)ri);
	} else {
		riders[ri].entering = false;
	}
	free_seen.erase(id);
	Rider &r = riders[ri];
	r.tick = p_t;
	r.zone = spaces.zones[p_zi].id;
	r.zi = p_zi;
	r.written = false;
	r.v = ps->body_get_state(r.rid, PhysicsServer3D::BODY_STATE_LINEAR_VELOCITY);
	r.w = ps->body_get_state(r.rid, PhysicsServer3D::BODY_STATE_ANGULAR_VELOCITY);
	_gravity(r, p_rb, spaces.zones[p_zi].accel);
	_damp(r, p_rb, p_zi);
	ridden[spaces.zones[p_zi].frame] = 1;
}

// Сопротивление пассажира системы по состоянию — её зоны (Area такой зоны тела не трогает — GravityZone): своё тела на
// сервере REPLACE, зона + своё узла (узел COMBINE) или своё узла (REPLACE); вращение — как было (зоны его не задают).
// Система по объёму — сопротивление зон движка. Запись — только при смене.
void FrameCarry::_damp(Rider &r_r, RigidBody3D *p_rb, int p_zi) {
	PhysicsServer3D *ps = PhysicsServer3D::get_singleton();
	const FrameSpaces::ZoneTick &z = spaces.zones[p_zi];
	if (!spaces.frames[z.frame].by_state) {
		if (r_r.damped) {
			ps->body_set_param(r_r.rid, PhysicsServer3D::BODY_PARAM_LINEAR_DAMP_MODE, (int)p_rb->get_linear_damp_mode());
			ps->body_set_param(r_r.rid, PhysicsServer3D::BODY_PARAM_LINEAR_DAMP, p_rb->get_linear_damp());
			r_r.damped = false;
		}
		return;
	}
	const bool combine = p_rb->get_linear_damp_mode() == RigidBody3D::DAMP_MODE_COMBINE;
	const real_t k = combine ? z.damp + p_rb->get_linear_damp() : p_rb->get_linear_damp();
	if ((int)ps->body_get_param(r_r.rid, PhysicsServer3D::BODY_PARAM_LINEAR_DAMP_MODE) != (int)PhysicsServer3D::BODY_DAMP_MODE_REPLACE) {
		ps->body_set_param(r_r.rid, PhysicsServer3D::BODY_PARAM_LINEAR_DAMP_MODE, (int)PhysicsServer3D::BODY_DAMP_MODE_REPLACE);
	}
	if (!Math::is_equal_approx((real_t)ps->body_get_param(r_r.rid, PhysicsServer3D::BODY_PARAM_LINEAR_DAMP), k)) {
		ps->body_set_param(r_r.rid, PhysicsServer3D::BODY_PARAM_LINEAR_DAMP, k);
	}
	r_r.damped = true;
}

// Тяжесть едущего тела — к полу системы постоянной силой; тяжесть PhysX (мира и зон) снята на сервере. Запись — только
// при смене (смена силы будит тело: в стоящей системе спящее спит).
void FrameCarry::_gravity(const Rider &p_r, RigidBody3D *p_rb, const Vector3 &p_accel) {
	PhysicsServer3D *ps = PhysicsServer3D::get_singleton();
	if ((double)ps->body_get_param(p_r.rid, PhysicsServer3D::BODY_PARAM_GRAVITY_SCALE) != 0.0) {
		ps->body_set_param(p_r.rid, PhysicsServer3D::BODY_PARAM_GRAVITY_SCALE, 0.0);
	}
	const Vector3 f = p_accel * (p_rb->get_mass() * p_rb->get_gravity_scale()); // своих постоянных сил у предметов нет
	if (!ps->body_get_constant_force(p_r.rid).is_equal_approx(f)) {
		ps->body_set_constant_force(p_r.rid, f);
	}
}

// Тело больше не едет: тяжесть и сопротивление сервера — по узлу, постоянной силы нет.
void FrameCarry::_restore(const Rider &p_r) {
	RigidBody3D *rb = _body(p_r.body);
	if (rb == nullptr) {
		return;
	}
	PhysicsServer3D *ps = PhysicsServer3D::get_singleton();
	ps->body_set_param(p_r.rid, PhysicsServer3D::BODY_PARAM_GRAVITY_SCALE, rb->get_gravity_scale());
	ps->body_set_constant_force(p_r.rid, Vector3());
	if (p_r.damped) {
		ps->body_set_param(p_r.rid, PhysicsServer3D::BODY_PARAM_LINEAR_DAMP_MODE, (int)rb->get_linear_damp_mode());
		ps->body_set_param(p_r.rid, PhysicsServer3D::BODY_PARAM_LINEAR_DAMP, rb->get_linear_damp());
	}
}

// Первая встреча: система по состоянию, в чьей зоне точка (только у систем — p_close), иначе корабль.
void FrameCarry::_own_at(Owner &r_o, const Vector3 &p_at, bool p_close) const {
	const int zi = p_close ? spaces.zone_at(p_at, 1) : -1;
	r_o.frame = zi >= 0 ? spaces.frames[spaces.zones[zi].frame].id : ObjectID();
	r_o.deep = 0.0;
	r_o.set = true;
}

// Индекс системы памяти p_o в spaces этого тика, если она по состоянию; иначе −1.
int FrameCarry::_state_frame(const Owner *p_o) const {
	if (p_o == nullptr || !p_o->frame.is_valid()) {
		return -1;
	}
	const int fi = spaces.frame(p_o->frame);
	return fi >= 0 && spaces.frames[fi].by_state ? fi : -1;
}

// Зона пространства по памяти r_o у точки p_at (−1 — корабль): системы нет в мире или она по объёму — корабль; страховка
// (p_insure — тело живёт физикой, а не в руке): точка дальше deep_margin от объёма своей системы deep_time подряд —
// корабль (числа и закон — игрока, PlayerZone).
int FrameCarry::_owned_zone(Owner &r_o, const Vector3 &p_at, bool p_insure, double p_dt, const Node *p_who) {
	if (!r_o.frame.is_valid()) {
		return -1;
	}
	const int fi = _state_frame(&r_o);
	int zi = fi >= 0 ? spaces.frame_zone(fi, p_at) : -1;
	if (zi >= 0 && p_insure && spaces.distance_out(fi, p_at) > deep_margin) {
		r_o.deep += p_dt;
		if (r_o.deep >= deep_time) {
			const Node *fn = Object::cast_to<Node>(ObjectDB::get_instance(spaces.frames[fi].id));
			print_line(vformat("[frame_riders] deep: %s out of %s -> ship", p_who ? String(p_who->get_name()) : String("?"), fn ? String(fn->get_path()) : String("?")));
			zi = -1;
		}
	} else {
		r_o.deep = 0.0;
	}
	if (zi < 0) {
		r_o.frame = ObjectID();
		r_o.deep = 0.0;
	}
	return zi;
}

// Скорость тела на шаг step системы: несение по полю главного тела системы + своя, повёрнутая шагом; поправка позы — на
// post. Вошедшее — без записи (скорость в мире та же), без поправки.
void FrameCarry::_carry(Rider &r_r, const Transform3D &p_step, const FrameSpaces::FrameTick &p_f) {
	if (p_step == Transform3D()) {
		if (r_r.written) {
			_write(r_r, r_r.v, r_r.w);
		}
		r_r.written = false;
		r_r.carried = false;
		r_r.u = Vector3();
		r_r.uw = Vector3();
		r_r.eps = Vector3();
		return;
	}
	RigidBody3D *rb = _body(r_r.body);
	if (rb == nullptr) {
		return;
	}
	const double hz = (double)Engine::get_singleton()->get_physics_ticks_per_second();
	const double dt = 1.0 / hz;
	const Vector3 c0 = p_f.query.xform(p_f.field); // центр масс главного тела в начале шага
	Quaternion q = p_step.basis.get_rotation_quaternion();
	if (q.w < 0.0) {
		q = -q; // короткий поворот — как PhysX у кинематики (ScKinematics)
	}
	// Ось — из вектора кватерниона: Quaternion::get_axis() у малого угла не нормирует ось
	const Vector3 qv(q.x, q.y, q.z);
	const double sn = qv.length();
	const double ang = 2.0 * Math::atan2(sn, (double)q.w);
	r_r.uw = sn > 1.0e-12 ? qv * (real_t)(ang * hz / sn) : Vector3();
	const Transform3D xf = rb->get_global_transform();
	const Vector3 p = xf.xform(r_r.com_l);
	r_r.u = (p_step.xform(c0) - c0) * (real_t)hz + r_r.uw.cross(p - c0);
	r_r.carried = true;
	if (r_r.entering) {
		r_r.eps = Vector3();
		return;
	}
	r_r.eps = p_step.xform(p) - p - r_r.u * (real_t)dt;
	const Basis rot(q);
	if (r_r.zi >= 0 && r_r.zi < (int)spaces.zones.size() && spaces.zones[r_r.zi].id == r_r.zone) {
		_gravity(r_r, rb, spaces.zones[r_r.zi].accel); // сила — к полу в позе commit (позже в тике — снова)
	}
	PhysicsDirectBodyState3D *st = PhysicsServer3D::get_singleton()->body_get_direct_state(r_r.rid);
	const double kl = st ? (double)st->get_total_linear_damp() : 0.0; // затухание, которое даст PhysX (зона + своё)
	const double ka = st ? (double)st->get_total_angular_damp() : 0.0;
	_write(r_r, r_r.u / (real_t)MAX(1.0 - kl * dt, DAMP_FLOOR) + rot.xform(r_r.v),
			r_r.uw / (real_t)MAX(1.0 - ka * dt, DAMP_FLOOR) + rot.xform(r_r.w));
	r_r.written = true;
}

void FrameCarry::_write(const Rider &p_r, const Vector3 &p_v, const Vector3 &p_w) {
	PhysicsServer3D *ps = PhysicsServer3D::get_singleton();
	ps->body_set_state(p_r.rid, PhysicsServer3D::BODY_STATE_LINEAR_VELOCITY, p_v);
	ps->body_set_state(p_r.rid, PhysicsServer3D::BODY_STATE_ANGULAR_VELOCITY, p_w);
}

// Шаг системы этого тика (ReferenceFrame.ride: сразу и на каждый commit этого тика) — всем её пассажирам этого тика;
// вне физ-тика (commit пробы между тиками — шаг уже прошёл) — не трогать.
void FrameCarry::_on_step(const Transform3D &p_step, int64_t p_frame) {
	const uint64_t t = Engine::get_singleton()->get_physics_frames();
	if (!Engine::get_singleton()->is_in_physics_frame() || t != pre_tick) {
		return;
	}
	const ObjectID fid = ObjectID((uint64_t)p_frame);
	const int fi = spaces.frame(fid);
	if (fi < 0) {
		return;
	}
	spaces.refresh_accel(fi); // тяжесть зон системы — в позе этого commit
	for (Rider &r : riders) {
		if (r.frame == fid && r.tick == t) {
			_carry(r, p_step, spaces.frames[fi]);
		}
	}
}

void FrameCarry::setup(const StringName &p_group) {
	group_name = p_group;
}

// Конец физ-тика (отложенный вызов после всех узлов): пространства тел, скорость шага системы — едущим.
void FrameCarry::pre(const Array &p_frames) {
	const uint64_t t = Engine::get_singleton()->get_physics_frames();
	pre_tick = t;
	seen = 0;
	if (p_frames.is_empty() && riders.is_empty()) {
		spaces.clear();
		ridden.clear();
		free_seen.clear();
		return;
	}
	spaces.sync(p_frames);
	ridden.clear();
	for (uint32_t i = 0; i < spaces.frames.size(); i++) {
		ridden.push_back(0);
	}
	const double dt = 1.0 / (double)Engine::get_singleton()->get_physics_ticks_per_second();
	SceneTree *tree = SceneTree::get_singleton();
	if (tree && group_name != StringName()) {
		const Vector<Node *> items = tree->get_nodes_in_group(group_name);
		for (Node *n : items) {
			RigidBody3D *rb = Object::cast_to<RigidBody3D>(n);
			if (rb == nullptr) {
				continue;
			}
			seen++;
			const ObjectID id = rb->get_instance_id();
			const Vector3 at = rb->get_global_position();
			const bool close = spaces.is_close(at);
			Owner *o = owned.getptr(id);
			if (o == nullptr) {
				o = &owned.insert(id, Owner())->value;
			}
			if (!o->set) {
				_own_at(*o, at, close); // первая встреча (предмет карты на старте, появился) — по точке, один раз
			}
			o->tick = t;
			const bool dyn = _dynamic(rb);
			int zi = _owned_zone(*o, at, dyn, dt, rb); // система по состоянию (в руке — без страховки)
			if (!o->frame.is_valid()) { // корабль: системы по объёму — геометрией
				if (!close) { // вдали от систем: пассажир — выходит, остальные не числятся
					if (_rider(id) >= 0) {
						_place(rb, -1, t);
					}
					continue;
				}
				zi = spaces.zone_at(at, 0);
			}
			_place(rb, dyn ? zi : -1, t);
		}
	}
	for (KeyValue<int64_t, Group> &kv : groups) {
		Group &g = kv.value;
		if (g.bodies.is_empty()) {
			continue;
		}
		seen++;
		RigidBody3D *anchor = _body(g.bodies[0]);
		const bool live = anchor && anchor->is_inside_tree();
		const Vector3 at = live ? anchor->get_global_position() : Vector3();
		const bool in_reach = live && spaces.is_close(at);
		int zi = -1;
		if (live) {
			if (!g.own.set) {
				_own_at(g.own, at, in_reach);
			}
			zi = _owned_zone(g.own, at, true, dt, anchor); // кукла живёт физикой (у следующего сети таз ведёт буфер)
			if (!g.own.frame.is_valid()) {
				zi = in_reach ? spaces.zone_at(at, 0) : -1;
			}
		}
		g.zone = zi >= 0 ? spaces.zones[zi].id : ObjectID();
		g.frame = zi >= 0 ? spaces.frames[spaces.zones[zi].frame].id : ObjectID();
		for (const ObjectID &b : g.bodies) {
			RigidBody3D *rb = _body(b);
			if (rb && (in_reach || zi >= 0 || _rider(b) >= 0)) {
				_place(rb, _dynamic(rb) ? zi : -1, t);
			}
		}
	}
	for (int i = (int)riders.size() - 1; i >= 0; i--) {
		if (riders[i].tick != t) {
			_restore(riders[i]);
			_erase((uint32_t)i);
		}
	}
	LocalVector<ObjectID> gone;
	for (const KeyValue<ObjectID, uint64_t> &kv : free_seen) {
		if (kv.value != t) {
			gone.push_back(kv.key);
		}
	}
	for (const ObjectID &id : gone) {
		free_seen.erase(id);
	}
	gone.clear();
	for (const KeyValue<ObjectID, Owner> &kv : owned) { // память тел, удалённых из мира (вне дерева, но живые — помнят)
		if (kv.value.tick != t && ObjectDB::get_instance(kv.key) == nullptr) {
			gone.push_back(kv.key);
		}
	}
	for (const ObjectID &id : gone) {
		owned.erase(id);
	}
	// Шаг системы — её пассажирам этого тика (ReferenceFrame.ride: сразу и на commit)
	for (uint32_t i = 0; i < spaces.frames.size(); i++) {
		if (!ridden[i]) {
			continue;
		}
		const ObjectID fid = spaces.frames[i].id;
		Callable *cb = step_cbs.getptr(fid);
		if (cb == nullptr) {
			cb = &step_cbs.insert(fid, callable_mp(this, &FrameCarry::_on_step).bind((int64_t)fid))->value;
		}
		const Callable on_step = *cb;
		Object *o = ObjectDB::get_instance(fid);
		if (o) {
			o->call(SNAME("ride"), on_step);
		}
	}
}

// Начало физ-тика (до узлов): несение прошлого шага — вычесть, поза — поправкой поля к шагу системы.
void FrameCarry::post() {
	PhysicsServer3D *ps = PhysicsServer3D::get_singleton();
	for (Rider &r : riders) {
		if (!r.carried) {
			continue;
		}
		r.carried = false;
		RigidBody3D *rb = _body(r.body);
		if (!_dynamic(rb)) {
			continue;
		}
		if ((double)r.eps.length_squared() > EPS_MIN * EPS_MIN) {
			Transform3D xf = ps->body_get_state(r.rid, PhysicsServer3D::BODY_STATE_TRANSFORM);
			xf.origin += r.eps;
			ps->body_set_state(r.rid, PhysicsServer3D::BODY_STATE_TRANSFORM, xf);
			// Без эха: поза уже на сервере (set_ignore_transform_notification у Node3D защищён; флаг уведомления — то же
			// условие постановки в очередь, Node3D::_propagate_transform_changed)
			const bool notify = rb->is_transform_notification_enabled();
			rb->set_notify_transform(false);
			rb->set_global_transform(xf);
			rb->set_notify_transform(notify);
		}
		const Vector3 v = ps->body_get_state(r.rid, PhysicsServer3D::BODY_STATE_LINEAR_VELOCITY);
		const Vector3 w = ps->body_get_state(r.rid, PhysicsServer3D::BODY_STATE_ANGULAR_VELOCITY);
		rb->set_linear_velocity(v - r.u);
		rb->set_angular_velocity(w - r.uw);
	}
}

// Группа тел (кукла): bodies — RigidBody3D, первое — якорь пространства группы.
void FrameCarry::add_group(int64_t p_id, const Array &p_bodies) {
	remove_group(p_id);
	Group g;
	for (int i = 0; i < p_bodies.size(); i++) {
		const Object *o = p_bodies[i].get_validated_object();
		if (o == nullptr) {
			continue;
		}
		g.bodies.push_back(o->get_instance_id());
		member_of.insert(o->get_instance_id(), p_id);
	}
	groups.insert(p_id, g);
}

void FrameCarry::remove_group(int64_t p_id) {
	Group *g = groups.getptr(p_id);
	if (g == nullptr) {
		return;
	}
	for (const ObjectID &b : g->bodies) {
		const int64_t *m = member_of.getptr(b);
		if (m && *m == p_id) {
			member_of.erase(b);
		}
	}
	groups.erase(p_id);
}

// Событие: пространство предмета p_body — система p_frame (null — корабль; система по объёму — тоже корабль: её
// пространство решает геометрия). Пишут: отпускание из руки, кобуры и бросок (зона держащего), ящик-тело в руке, смена
// владельца в сети, расстановка. Скорость тела писатель задаёт в осях этого пространства.
void FrameCarry::set_space(Object *p_body, Object *p_frame) {
	if (p_body == nullptr) {
		return;
	}
	Owner o;
	o.frame = p_frame ? p_frame->get_instance_id() : ObjectID();
	o.set = true;
	o.tick = pre_tick;
	owned[p_body->get_instance_id()] = o;
}

// Событие: пространство группы p_id (кукла: взятие — пространство робота) — система p_frame (null — корабль). Геттеры
// видят его сразу (до конца тика).
void FrameCarry::set_group_space(int64_t p_id, Object *p_frame) {
	Group *g = groups.getptr(p_id);
	if (g == nullptr) {
		return;
	}
	g->own.frame = p_frame ? p_frame->get_instance_id() : ObjectID();
	g->own.deep = 0.0;
	g->own.set = true;
	const int fi = _state_frame(&g->own);
	const RigidBody3D *anchor = g->bodies.is_empty() ? nullptr : _body(g->bodies[0]);
	const int zi = fi >= 0 ? spaces.frame_zone(fi, anchor ? anchor->get_global_position() : Vector3()) : -1;
	g->zone = zi >= 0 ? spaces.zones[zi].id : ObjectID();
	g->frame = zi >= 0 ? spaces.frames[fi].id : ObjectID();
}

// Страховка (числа игрока — PlayerZone.DEEP_TIME, DEEP_MARGIN): с, м.
void FrameCarry::set_insurance(double p_time, double p_margin) {
	deep_time = p_time;
	deep_margin = p_margin;
}

// Память пространства предмета (система по состоянию; в руке и кобуре — тоже) или группы тела; null — корабль, не
// встречалось или система по объёму.
Object *FrameCarry::space_state(Object *p_body) const {
	if (p_body == nullptr) {
		return nullptr;
	}
	const ObjectID id = p_body->get_instance_id();
	const int64_t *m = member_of.getptr(id);
	if (m) {
		const Group *g = groups.getptr(*m);
		return g && _state_frame(&g->own) >= 0 ? ObjectDB::get_instance(g->own.frame) : nullptr;
	}
	const Owner *o = owned.getptr(id);
	return _state_frame(o) >= 0 ? ObjectDB::get_instance(o->frame) : nullptr;
}

// Подвижная система тела (по последнему pre): пассажир — его система; тело группы — пространство группы (и
// кинематическое); динамическое тело системы по состоянию, ещё не пассажир (стало динамическим в этом тике), — она;
// иначе null (корабль).
Object *FrameCarry::frame_of(Object *p_body) const {
	if (p_body == nullptr) {
		return nullptr;
	}
	const ObjectID id = p_body->get_instance_id();
	const int ri = _rider(id);
	if (ri >= 0) {
		return ObjectDB::get_instance(riders[ri].frame);
	}
	const int64_t *m = member_of.getptr(id);
	if (m) {
		const Group *g = groups.getptr(*m);
		return g ? ObjectDB::get_instance(g->frame) : nullptr;
	}
	const Owner *o = owned.getptr(id);
	if (_state_frame(o) >= 0 && _dynamic(Object::cast_to<RigidBody3D>(p_body))) {
		return ObjectDB::get_instance(o->frame);
	}
	return nullptr;
}

// Зона подвижной системы тела (по последнему pre; динамическое тело системы по состоянию, ещё не пассажир, — её зона у
// точки тела); null — вне пространств.
Object *FrameCarry::zone_of(Object *p_body) const {
	if (p_body == nullptr) {
		return nullptr;
	}
	const ObjectID id = p_body->get_instance_id();
	const int ri = _rider(id);
	if (ri >= 0) {
		return ObjectDB::get_instance(riders[ri].zone);
	}
	const int64_t *m = member_of.getptr(id);
	if (m) {
		const Group *g = groups.getptr(*m);
		return g ? ObjectDB::get_instance(g->zone) : nullptr;
	}
	const Owner *o = owned.getptr(id);
	const int fi = _state_frame(o);
	RigidBody3D *rb = Object::cast_to<RigidBody3D>(p_body);
	if (fi >= 0 && _dynamic(rb)) {
		const int zi = spaces.frame_zone(fi, rb->get_global_position());
		return zi >= 0 ? ObjectDB::get_instance(spaces.zones[zi].id) : nullptr;
	}
	return nullptr;
}

void FrameCarry::_bind_methods() {
	ClassDB::bind_method(D_METHOD("setup", "group"), &FrameCarry::setup);
	ClassDB::bind_method(D_METHOD("pre", "frames"), &FrameCarry::pre);
	ClassDB::bind_method(D_METHOD("post"), &FrameCarry::post);
	ClassDB::bind_method(D_METHOD("add_group", "id", "bodies"), &FrameCarry::add_group);
	ClassDB::bind_method(D_METHOD("remove_group", "id"), &FrameCarry::remove_group);
	ClassDB::bind_method(D_METHOD("set_space", "body", "frame"), &FrameCarry::set_space);
	ClassDB::bind_method(D_METHOD("set_group_space", "id", "frame"), &FrameCarry::set_group_space);
	ClassDB::bind_method(D_METHOD("set_insurance", "time", "margin"), &FrameCarry::set_insurance);
	ClassDB::bind_method(D_METHOD("space_state", "body"), &FrameCarry::space_state);
	ClassDB::bind_method(D_METHOD("frame_of", "body"), &FrameCarry::frame_of);
	ClassDB::bind_method(D_METHOD("zone_of", "body"), &FrameCarry::zone_of);
	ClassDB::bind_method(D_METHOD("count"), &FrameCarry::count);
	ClassDB::bind_method(D_METHOD("get_seen"), &FrameCarry::get_seen);
}
