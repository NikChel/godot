#include "enemy_bodies.h"

#include "core/config/engine.h"
#include "core/config/project_settings.h"
#include "core/math/math_funcs.h"
#include "core/object/callable_mp.h"
#include "core/object/class_db.h"
#include "core/os/os.h"
#include "scene/3d/physics/area_3d.h"
#include "scene/3d/physics/character_body_3d.h"
#include "scene/3d/physics/rigid_body_3d.h"
#include "scene/main/scene_tree.h"
#include "scene/resources/3d/world_3d.h"

static const real_t LN2 = 0.6931471805599453f;
static const Vector3 UP_AXIS = Vector3(0.0f, 1.0f, 0.0f);

EnemyBodies::~EnemyBodies() {
	PhysicsServer3D *ps = PhysicsServer3D::get_singleton();
	if (ps == nullptr) {
		return;
	}
	if (query_sphere.is_valid()) {
		ps->free_rid(query_sphere);
	}
	for (const Body &b : bodies) {
		if (b.sight_shape.is_valid()) {
			ps->free_rid(b.sight_shape);
		}
	}
}

bool EnemyBodies::_valid(int p_h) const {
	return p_h >= 0 && p_h < (int)bodies.size() && bodies[p_h].used;
}

void EnemyBodies::setup(const Ref<EnemyWorld> &p_crowd, const Ref<EnemyViews> &p_views, Node3D *p_root) {
	views = p_views;
	spaces.clear();
	Space s;
	s.crowd = p_crowd;
	s.node_id = p_root ? p_root->get_instance_id() : ObjectID();
	spaces.push_back(s);
	_space_xforms();
}

int EnemyBodies::space_add(const Ref<EnemyWorld> &p_crowd, Node3D *p_frame) {
	ERR_FAIL_NULL_V(p_frame, -1);
	ERR_FAIL_COND_V_MSG(spaces.is_empty(), -1, "EnemyBodies: setup first (space 0 — the ship).");
	Space s;
	s.crowd = p_crowd;
	s.node_id = p_frame->get_instance_id();
	s.frame = true;
	spaces.push_back(s);
	_space_xforms();
	SceneTree *st = SceneTree::get_singleton();
	const Callable post = callable_mp(this, &EnemyBodies::_post_hits);
	if (st != nullptr && !st->is_connected(SNAME("physics_frame"), post)) {
		st->connect(SNAME("physics_frame"), post); // Перенос хит-тел шагом системы — в начале тика (EnemyHitRide)
	}
	return (int)spaces.size() - 1;
}

void EnemyBodies::space_set_ready(int p_space, bool p_ready) {
	ERR_FAIL_INDEX(p_space, (int)spaces.size());
	spaces[p_space].ready = p_ready;
}

void EnemyBodies::_ride_hits() {
	for (uint32_t i = 1; i < spaces.size(); i++) {
		Object *o = spaces[i].frame ? ObjectDB::get_instance(spaces[i].node_id) : nullptr;
		if (o != nullptr) {
			o->call(SNAME("ride"), callable_mp(this, &EnemyBodies::_carry_hits).bind((int)i));
		}
	}
}

void EnemyBodies::_carry_hits(const Transform3D &p_step, int p_space) {
	const uint64_t now = Engine::get_singleton()->get_physics_frames();
	for (Body &b : bodies) {
		if (!b.used || b.dead || b.space != p_space) {
			continue;
		}
		const ObjectID ids[EnemyHitRide::COUNT] = { b.tumb.hit_id, b.arms.tumb[0].hit_id, b.arms.tumb[1].hit_id };
		b.hit_ride.record(ids, now, p_step);
	}
}

void EnemyBodies::_post_hits() {
	for (Body &b : bodies) {
		b.hit_ride.apply();
	}
}

void EnemyBodies::set_floor_spaces(const PackedInt64Array &p_ids, const PackedInt32Array &p_spaces) {
	ERR_FAIL_COND(p_ids.size() != p_spaces.size());
	floor_space.clear();
	for (int i = 0; i < p_ids.size(); i++) {
		floor_space.insert(ObjectID((uint64_t)p_ids[i]), p_spaces[i]);
	}
}

// Позы пространств этого тика: корабль — поза корня карты; подвижное — query_xform (согласована с запросами
// физики тика, не зависит от порядка нод).
void EnemyBodies::_space_xforms() {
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

EnemyWorld *EnemyBodies::_crowd(const Body &p_b) const {
	return p_b.space < (int)spaces.size() ? spaces[p_b.space].crowd.ptr() : nullptr; // Нет толпы — nullptr
}

bool EnemyBodies::_nav_ok(const Body &p_b) const {
	return p_b.crowd >= 0 && p_b.space < (int)spaces.size() && spaces[p_b.space].ready && spaces[p_b.space].crowd.is_valid();
}

int EnemyBodies::body_add(CharacterBody3D *p_body, Area3D *p_item_zone, int p_view, int p_slot, real_t p_speed, real_t p_yaw) {
	ERR_FAIL_NULL_V(p_body, -1);
	int h;
	if (!free_handles.is_empty()) {
		h = free_handles[free_handles.size() - 1];
		free_handles.resize(free_handles.size() - 1);
	} else {
		h = (int)bodies.size();
		const uint32_t n = bodies.size() + 1;
		bodies.resize(n);
	}
	Body &b = bodies[h];
	b = Body();
	b.used = true;
	b.body_id = p_body->get_instance_id();
	b.zone_id = p_item_zone ? p_item_zone->get_instance_id() : ObjectID();
	b.view = p_view;
	b.slot = p_slot;
	b.speed = p_speed;
	b.yaw = p_yaw;
	b.up = p_body->get(SNAME("up_direction"));
	b.platform_layers = p_body->get_platform_floor_layers();
	// Новое тело — в пространстве корабля; в другое переведёт правило пола
	if (!spaces.is_empty() && spaces[0].crowd.is_valid()) {
		_space_xforms();
		b.crowd = spaces[0].crowd->agent_add(spaces[0].inv.xform(p_body->get_global_position()));
		_set_backoff_agent(b);
	}
	return h;
}

void EnemyBodies::body_remove(int p_h) {
	ERR_FAIL_COND(!_valid(p_h));
	Body &b = bodies[p_h];
	CharacterBody3D *body = Object::cast_to<CharacterBody3D>(ObjectDB::get_instance(b.body_id));
	if (body != nullptr) {
		_ghost_tick(p_h, b, body, false);
	}
	_link_release(p_h, b);
	EnemyWorld *c = _crowd(b);
	if (c != nullptr && b.crowd >= 0) {
		c->agent_remove(b.crowd);
	}
	if (b.sight_shape.is_valid() && PhysicsServer3D::get_singleton()) {
		PhysicsServer3D::get_singleton()->free_rid(b.sight_shape);
	}
	b = Body();
	free_handles.push_back(p_h);
}

void EnemyBodies::body_kill(int p_h) {
	ERR_FAIL_COND(!_valid(p_h));
	Body &b = bodies[p_h];
	if (b.dead) {
		return;
	}
	b.dead_stats = body_crowd_stats(p_h);
	b.dead = true;
	CharacterBody3D *body = Object::cast_to<CharacterBody3D>(ObjectDB::get_instance(b.body_id));
	if (body != nullptr) {
		_ghost_tick(p_h, b, body, false);
	}
	_link_release(p_h, b);
	b.link_state = LINK_NONE;
	b.link = -1;
	b.portal_space = -1;
	EnemyWorld *c = _crowd(b);
	if (c != nullptr && b.crowd >= 0) {
		c->agent_remove(b.crowd);
		b.crowd = -1;
	}
	if (views.is_valid() && b.view >= 0) {
		views->view_set_active(b.view, false);
	}
}

// Смена пространства: тело на месте в мире; толпа старого отпускает агента, новая берёт (путь — заново); поза тела —
// базис системы нового (как PlayerFrame.switch_to), взгляд в мире тот же; связь отпускается.
void EnemyBodies::_set_space(int p_h, Body &r_b, int p_space, CharacterBody3D *p_body) {
	_link_release(p_h, r_b);
	r_b.link_state = LINK_NONE;
	r_b.link = -1;
	EnemyWorld *old = _crowd(r_b);
	if (old != nullptr && r_b.crowd >= 0) {
		old->agent_remove(r_b.crowd);
	}
	r_b.crowd = -1;
	const Vector3 fwd = _forward(r_b, r_b.frame_last); // Взгляд (мир) до смены
	r_b.space = p_space;
	const Space &sp = spaces[p_space];
	const Vector3 pos = p_body->get_global_position();
	if (sp.crowd.is_valid() && r_b.move != MOVE_FLY) { // Летящего толпа не видит (агент — на посадке)
		r_b.crowd = sp.crowd->agent_add(sp.inv.xform(pos));
		_set_backoff_agent(r_b);
	}
	r_b.frame_last = _frame_xform(r_b);
	// Опора подвижного пространства не добавляет телу свою скорость: перенос — _carry (как PlayerFrame.switch_to)
	p_body->set_platform_floor_layers(sp.frame ? 0 : r_b.platform_layers);
	const Vector3 vel = p_body->get_velocity();
	p_body->set_global_transform(Transform3D(r_b.frame_last.basis, pos));
	p_body->set_velocity(vel);
	r_b.up = r_b.frame_last.basis.get_column(1).normalized();
	p_body->set(SNAME("up_direction"), r_b.up);
	const Vector3 fl = r_b.frame_last.basis.xform_inv(fwd);
	r_b.yaw = Math::atan2(-fl.x, -fl.z);
	r_b.hint = -1;
	r_b.fly_path.clear(); // Путь лётом — сетки старого пространства
	r_b.fly_path_space = -1;
	r_b.fly_req_space = -1;
	space_changes++;
}

// Правило пола (spec §3): пространство тела — владелец тела опоры под ногами (set_floor_spaces); луч вниз — в тик
// касания после полёта и раз в FLOOR_CHECK_TICKS (сдвиг по слоту). Опора не из таблицы (предмет, игрок, ходок) —
// без смены. true — пространство сменилось.
bool EnemyBodies::_follow_floor(int p_h, Body &r_b, CharacterBody3D *p_body, uint64_t p_now) {
	const bool on = p_body->is_on_floor();
	const bool landed = on && !r_b.was_floor;
	r_b.was_floor = on;
	if (!on || (!landed && (p_now + (uint64_t)r_b.slot) % FLOOR_CHECK_TICKS != 0) || floor_space.is_empty()) {
		return false;
	}
	const Vector3 pos = p_body->get_global_position();
	PhysicsDirectSpaceState3D::RayParameters rq;
	rq.from = pos + r_b.up * FLOOR_RAY_UP;
	rq.to = pos - r_b.up * FLOOR_RAY_DOWN;
	rq.collision_mask = FLOOR_LAYER;
	rq.exclude.insert(p_body->get_rid());
	PhysicsDirectSpaceState3D::RayResult hit;
	if (!p_body->get_world_3d()->get_direct_space_state()->intersect_ray(rq, hit)) {
		return false;
	}
	const int *s = floor_space.getptr(hit.collider_id);
	if (s == nullptr || *s == r_b.space || *s < 0 || *s >= (int)spaces.size()) {
		return false;
	}
	_set_space(p_h, r_b, *s, p_body);
	return true;
}

void EnemyBodies::body_teleport(int p_h, int p_space, const Transform3D &p_world) {
	ERR_FAIL_COND(!_valid(p_h));
	ERR_FAIL_INDEX(p_space, (int)spaces.size());
	Body &b = bodies[p_h];
	CharacterBody3D *body = Object::cast_to<CharacterBody3D>(ObjectDB::get_instance(b.body_id));
	ERR_FAIL_NULL(body);
	_space_xforms(); // Вызов из физ-тика площадки — поза пространства этого тика
	body->set_global_position(p_world.origin);
	body->set_velocity(Vector3());
	_set_space(p_h, b, p_space, body);
	b.portal_space = -1;
	const Vector3 f = b.frame_last.basis.xform_inv(-p_world.basis.get_column(2)); // Взгляд по −Z цели в системе
	b.yaw = Math::atan2(-f.x, -f.z);
	b.on_step = false;
	b.lag_prev = 0.0f;
	b.lag_curr = 0.0f;
	b.was_floor = false; // Касание после переноса — проверка пола
	b.lean_space = -1; // Перенос — не ход: вход наклона этого тика 0
	if (views.is_valid() && b.view >= 0) {
		views->view_reset(b.view);
	}
}

// Смена пространства на месте (заголовок «Лифт для летящих»): поза и скорость в мире те же; вход наклона — без разрыва
// (поза прошлого тика — в системе нового пространства).
void EnemyBodies::body_set_space(int p_h, int p_space) {
	ERR_FAIL_COND(!_valid(p_h));
	ERR_FAIL_INDEX(p_space, (int)spaces.size());
	Body &b = bodies[p_h];
	if (b.space == p_space) {
		return;
	}
	CharacterBody3D *body = Object::cast_to<CharacterBody3D>(ObjectDB::get_instance(b.body_id));
	ERR_FAIL_NULL(body);
	_space_xforms(); // Вызов из физ-тика до tick — позы пространств этого тика
	const Transform3D old_fx = b.frame_last;
	const bool lean = b.lean_space == b.space;
	_set_space(p_h, b, p_space, body);
	b.portal_space = -1;
	if (lean) {
		b.lean_from = b.frame_last.affine_inverse().xform(old_fx.xform(b.lean_from));
		b.lean_space = p_space;
	}
}

int EnemyBodies::body_space(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), 0);
	return bodies[p_h].space;
}

void EnemyBodies::body_set_point(int p_h, const Vector3 &p_world) {
	ERR_FAIL_COND(!_valid(p_h));
	Body &b = bodies[p_h];
	if (!b.point_set) { // Путь лётом — к прежней цели: к точке — новый запрос сразу
		b.fly_path_space = -1;
		b.fly_req_space = -1;
	}
	b.point_set = true;
	b.world = p_world;
	b.stop_dist = POINT_STOP;
	b.moving = true;
}

void EnemyBodies::body_clear_point(int p_h) {
	ERR_FAIL_COND(!_valid(p_h));
	Body &b = bodies[p_h];
	if (b.point_set) { // Путь лётом — к точке: к цели мозга — новый запрос сразу
		b.fly_path_space = -1;
		b.fly_req_space = -1;
	}
	b.point_set = false;
	b.moving = false;
	b.stop_dist = STRIKE_STOP;
	b.brain = BRAIN_IDLE;
}

void EnemyBodies::body_set_path(int p_h, const PackedVector3Array &p_points, const Vector3 &p_target, const PackedInt32Array &p_links) {
	ERR_FAIL_COND(!_valid(p_h));
	Body &b = bodies[p_h];
	// Пеший путь для выбора полёта: длина и зазор конца до цели (пустой — пешком не достать)
	b.path_known = true;
	b.path_len = 0.0f;
	for (int i = 1; i < p_points.size(); i++) {
		b.path_len += p_points[i - 1].distance_to(p_points[i]);
	}
	b.path_gap = p_points.is_empty() ? (real_t)Math::INF : p_points[p_points.size() - 1].distance_to(p_target);
	if (b.move == MOVE_FLY) { // Летящему вне сетки полёта — путь сетки навигации его пространства (заголовок)
		b.fly_path.resize((uint32_t)p_points.size());
		for (int i = 0; i < p_points.size(); i++) {
			b.fly_path[i] = p_points[i];
		}
		b.fly_path_i = 0;
		b.fly_path_space = b.space;
		return;
	}
	EnemyWorld *c = _crowd(b);
	if (c != nullptr && b.crowd >= 0) {
		c->agent_set_path(b.crowd, p_points, p_target, p_links);
	}
}

void EnemyBodies::body_set_attack(int p_h, real_t p_windup_time, real_t p_recover_time, int p_shots, real_t p_shot_interval, real_t p_range_min, real_t p_range_want, real_t p_range_max) {
	ERR_FAIL_COND(!_valid(p_h));
	Body &b = bodies[p_h];
	b.windup_s = MAX(p_windup_time, 0.0f);
	b.recover_s = MAX(p_recover_time, 0.0f);
	b.shots = MAX(p_shots, 1);
	b.shot_gap_s = MAX(p_shot_interval, 0.0f);
	b.fire_max = MAX(p_range_max, 0.0f);
	b.fire_min = CLAMP(p_range_min, 0.0f, b.fire_max);
	b.fire_want = CLAMP(p_range_want, b.fire_min, b.fire_max);
}

bool EnemyBodies::body_sees(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), false);
	return bodies[p_h].seen;
}

bool EnemyBodies::body_away(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), false);
	return bodies[p_h].away;
}

void EnemyBodies::body_set_muzzles(int p_h, const PackedVector3Array &p_muzzles, real_t p_radius) {
	ERR_FAIL_COND(!_valid(p_h));
	Body &b = bodies[p_h];
	b.muzzles = p_muzzles;
	b.sight_r = MAX(p_radius, 0.0f);
	PhysicsServer3D *ps = PhysicsServer3D::get_singleton();
	if (b.sight_r > 0.0f && !p_muzzles.is_empty()) {
		if (!b.sight_shape.is_valid()) {
			b.sight_shape = ps->sphere_shape_create();
		}
		ps->shape_set_data(b.sight_shape, b.sight_r);
	} else if (b.sight_shape.is_valid()) {
		ps->free_rid(b.sight_shape);
		b.sight_shape = RID();
	}
	b.seen_id = ObjectID(); // Видимость — заново, по новым линиям
}

Vector4 EnemyBodies::body_lean(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), Vector4());
	const EnemyAnim &a = bodies[p_h].anim;
	return Vector4(a.lean.x, a.lean.y, a.lean_vel.x, a.lean_vel.y);
}

void EnemyBodies::body_add_hits(int p_h, int p_hits) {
	ERR_FAIL_COND(!_valid(p_h));
	bodies[p_h].hits += p_hits;
}

void EnemyBodies::body_set_net_id(int p_h, int p_net_id) {
	ERR_FAIL_COND(!_valid(p_h));
	bodies[p_h].net_id = p_net_id;
}

real_t EnemyBodies::body_yaw(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), 0.0f);
	return bodies[p_h].yaw;
}

Vector3 EnemyBodies::body_forward(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), Vector3(0.0f, 0.0f, -1.0f));
	const Body &b = bodies[p_h];
	return _forward(b, _frame_xform(b));
}

Transform3D EnemyBodies::body_frame_xform(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), Transform3D());
	return _frame_xform(bodies[p_h]);
}

int EnemyBodies::body_state(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), EnemyWorld::AGENT_IDLE);
	return bodies[p_h].state;
}

void EnemyBodies::body_set_tumbler(int p_h, Node3D *p_hit_body, real_t p_inertia, real_t p_frequency, real_t p_damping, real_t p_fall_angle, real_t p_down_angle, real_t p_height, real_t p_down_time, real_t p_rise_time, real_t p_stagger_angle, real_t p_knockback) {
	ERR_FAIL_COND(!_valid(p_h));
	EnemyTumbler &t = bodies[p_h].tumb;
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

// Толчок: наклон и отброс — горизонталь импульса (кадр основания) в скорость тела; летящему — весь импульс.
void EnemyBodies::body_push(int p_h, const Vector3 &p_r, const Vector3 &p_j) {
	ERR_FAIL_COND(!_valid(p_h));
	Body &b = bodies[p_h];
	if (b.dead) {
		return;
	}
	b.tumb.push(p_r, p_j);
	CharacterBody3D *body = Object::cast_to<CharacterBody3D>(ObjectDB::get_instance(b.body_id));
	if (body != nullptr) {
		const Vector3 j = (b.move == MOVE_FLY ? p_j : Vector3(p_j.x, 0.0f, p_j.z)) * b.tumb.knockback;
		body->set_velocity(body->get_velocity() + _frame_xform(b).basis.xform(j));
	}
}

bool EnemyBodies::body_knock(int p_h) {
	ERR_FAIL_COND_V(!_valid(p_h), false);
	Body &b = bodies[p_h];
	return !b.dead && b.tumb.knock();
}

Transform3D EnemyBodies::body_tumble_base(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), Transform3D());
	const Body &b = bodies[p_h];
	CharacterBody3D *body = Object::cast_to<CharacterBody3D>(ObjectDB::get_instance(b.body_id));
	ERR_FAIL_NULL_V(body, Transform3D());
	return _tumble_base(b, body);
}

Vector3 EnemyBodies::body_tumble_spin(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), Vector3());
	return bodies[p_h].tumb.spin;
}

Vector3 EnemyBodies::body_tilt(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), Vector3());
	return bodies[p_h].tumb.tilt;
}

int EnemyBodies::body_tumble_state(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), EnemyTumbler::STAND);
	return bodies[p_h].tumb.state;
}

void EnemyBodies::body_set_ragdoll(int p_h, bool p_on, Node3D *p_pelvis) {
	ERR_FAIL_COND(!_valid(p_h));
	Body &b = bodies[p_h];
	b.ragdoll = p_on;
	b.follow_id = (p_on && p_pelvis != nullptr) ? p_pelvis->get_instance_id() : ObjectID();
}

void EnemyBodies::body_set_knockdown(int p_h, real_t p_pivot_height, real_t p_knock_time) {
	ERR_FAIL_COND(!_valid(p_h));
	EnemyTumbler &t = bodies[p_h].tumb;
	t.pivot_h = MAX(p_pivot_height, 0.0f);
	t.knock_time = MAX(p_knock_time, 0.0f);
}

void EnemyBodies::body_set_rig(int p_h, const Ref<EnemyRig> &p_rig, Node3D *p_arm_l, Node3D *p_arm_r) {
	ERR_FAIL_COND(!_valid(p_h));
	ERR_FAIL_COND(p_rig.is_null() || !p_rig->is_built());
	Body &b = bodies[p_h];
	b.rig = p_rig;
	b.anim = EnemyAnim();
	b.arms.setup(0, p_arm_l, **p_rig);
	b.arms.setup(1, p_arm_r, **p_rig);
}

void EnemyBodies::body_play(int p_h, const StringName &p_clip) {
	ERR_FAIL_COND(!_valid(p_h));
	Body &b = bodies[p_h];
	ERR_FAIL_COND(b.rig.is_null());
	const int c = b.rig->clip_find(p_clip);
	ERR_FAIL_COND_MSG(c < 0, vformat("EnemyBodies: no clip %s.", p_clip));
	b.anim.request(c);
}

bool EnemyBodies::body_acting(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), false);
	return bodies[p_h].anim.busy();
}

int EnemyBodies::body_anim_clip(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), -1);
	return bodies[p_h].anim.clip;
}

real_t EnemyBodies::body_anim_rate(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), 0.0f);
	return bodies[p_h].anim.rate;
}

void EnemyBodies::body_set_arm_tumbler(int p_h, int p_side, real_t p_inertia, real_t p_frequency, real_t p_damping, real_t p_limit) {
	ERR_FAIL_COND(!_valid(p_h));
	ERR_FAIL_INDEX(p_side, EnemyRig::ARMS);
	EnemyTumbler &t = bodies[p_h].arms.tumb[p_side];
	t.inertia = p_inertia;
	t.frequency = p_frequency;
	t.damping = p_damping;
	t.fall_angle = p_limit;
}

void EnemyBodies::body_arm_push(int p_h, int p_side, const Vector3 &p_r, const Vector3 &p_j) {
	ERR_FAIL_COND(!_valid(p_h));
	ERR_FAIL_INDEX(p_side, EnemyRig::ARMS);
	if (!bodies[p_h].dead) {
		bodies[p_h].arms.tumb[p_side].push(p_r, p_j);
	}
}

Transform3D EnemyBodies::body_arm_base(int p_h, int p_side) const {
	ERR_FAIL_COND_V(!_valid(p_h), Transform3D());
	ERR_FAIL_INDEX_V(p_side, EnemyRig::ARMS, Transform3D());
	return bodies[p_h].arms.base[p_side];
}

Vector3 EnemyBodies::body_arm_spin(int p_h, int p_side) const {
	ERR_FAIL_COND_V(!_valid(p_h), Vector3());
	ERR_FAIL_INDEX_V(p_side, EnemyRig::ARMS, Vector3());
	return bodies[p_h].arms.tumb[p_side].spin;
}

Vector3 EnemyBodies::body_arm_tilt(int p_h, int p_side) const {
	ERR_FAIL_COND_V(!_valid(p_h), Vector3());
	ERR_FAIL_INDEX_V(p_side, EnemyRig::ARMS, Vector3());
	return bodies[p_h].arms.tumb[p_side].tilt;
}

int EnemyBodies::body_wake_state(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), EnemyWake::SLEEP);
	return bodies[p_h].wake.state;
}

int EnemyBodies::body_brain(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), BRAIN_IDLE);
	return bodies[p_h].brain;
}

bool EnemyBodies::body_moving(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), false);
	return bodies[p_h].moving;
}

int EnemyBodies::body_strikes(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), 0);
	return bodies[p_h].strikes;
}

int EnemyBodies::body_hits(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), 0);
	return bodies[p_h].hits;
}

int EnemyBodies::body_tier(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), TIER_NEAR);
	return bodies[p_h].tier;
}

real_t EnemyBodies::body_want_speed(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), 0.0f);
	return bodies[p_h].want_speed;
}

Vector3 EnemyBodies::body_path_from(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), Vector3());
	return bodies[p_h].path_from;
}

Vector3 EnemyBodies::body_goal(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), Vector3());
	return bodies[p_h].goal;
}

int EnemyBodies::body_path_requests(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), 0);
	return bodies[p_h].path_requests;
}

// x — застреваний, y — BLOCKED, z — уступок (после смерти — на момент смерти).
Vector3i EnemyBodies::body_crowd_stats(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), Vector3i());
	const Body &b = bodies[p_h];
	EnemyWorld *c = _crowd(b);
	if (c == nullptr || b.crowd < 0) {
		return b.dead_stats;
	}
	return Vector3i(c->agent_stuck_total(b.crowd), c->agent_blocked_total(b.crowd), c->agent_yield_total(b.crowd));
}

int64_t EnemyBodies::body_net_tick(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), -1);
	return bodies[p_h].net_tick;
}

Vector3 EnemyBodies::body_net_pos(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), Vector3());
	return bodies[p_h].net_pos;
}

void EnemyBodies::set_players(const PackedVector3Array &p_pos, const PackedByteArray &p_alive, const PackedInt64Array &p_ids, const PackedByteArray &p_sides) {
	ERR_FAIL_COND(p_alive.size() != p_pos.size() || p_ids.size() != p_pos.size());
	ERR_FAIL_COND(!p_sides.is_empty() && p_sides.size() != p_pos.size());
	players_pos = p_pos;
	players_alive = p_alive;
	players_side = p_sides;
	players_id.resize((uint32_t)p_ids.size());
	for (int i = 0; i < p_ids.size(); i++) {
		players_id[i] = ObjectID((uint64_t)p_ids[i]);
	}
}

void EnemyBodies::set_nav_ready(bool p_ready) {
	space_set_ready(0, p_ready);
}

void EnemyBodies::set_tier_override(int p_tier) {
	tier_override = p_tier;
}

void EnemyBodies::_emit(int p_kind, int p_h) {
	events.push_back(p_kind);
	events.push_back(p_h);
}

PackedInt32Array EnemyBodies::tick(real_t p_delta) {
	const uint64_t t0 = OS::get_singleton()->get_ticks_usec();
	events.clear();
	tick_dt = p_delta;
	tier_counts[TIER_NEAR] = 0;
	tier_counts[TIER_FAR] = 0;
	rest_count = 0;
	fly_count = 0;
	_space_xforms();
	gzones.refresh();
	_priority_to_spaces(); // До первого запроса толпы в тике (_links_tick спрашивает count_near)
	_links_tick(p_delta);
	const uint64_t now = Engine::get_singleton()->get_physics_frames();
	if (!spaces.is_empty()) {
		_flight_targets(now); // Центры летящих — всегда (висят и без сетки); цели полей — при готовой сетке
	}
	for (uint32_t h = 0; h < bodies.size(); h++) {
		Body &b = bodies[h];
		if (!b.used || b.dead) {
			continue;
		}
		CharacterBody3D *body = Object::cast_to<CharacterBody3D>(ObjectDB::get_instance(b.body_id));
		if (body == nullptr || !body->is_inside_tree()) {
			continue;
		}
		_tick_body((int)h, b, body, now, p_delta);
		if (_wake(b, body, p_delta)) { // Поза тела этого тика — окончательная
			b.tumb.place(_tumble_base(b, body), b.yaw); // Поза хит-тела — как у модели (наклон × взгляд)
			if (b.rig.is_valid()) {
				b.arms.place(**b.rig, b.anim, _avatar_xf(b, body));
			}
		}
	}
	if (spaces.size() > 1) {
		callable_mp(this, &EnemyBodies::_ride_hits).call_deferred(); // Позы хит-тел этого тика уже поставлены
	}
	last_tick_usec = OS::get_singleton()->get_ticks_usec() - t0;
	return events;
}

// Порядок — EnemyWalker._physics_process (до этапа 2); связь — своя ветка (enemy_bodies_links.cpp).
void EnemyBodies::_tick_body(int p_h, Body &r_b, CharacterBody3D *p_body, uint64_t p_now, real_t p_dt) {
	Transform3D fx = _carry(r_b, p_body);
	const uint8_t was = r_b.tumb.state;
	if (r_b.tumb.step(p_dt)) {
		r_b.tumb.log_state();
		if (r_b.tumb.state == EnemyTumbler::FALLING) {
			_emit(EVENT_FALL, p_h);
		} else if (r_b.ragdoll && r_b.tumb.state != EnemyTumbler::DOWN && (was == EnemyTumbler::FALLING || was == EnemyTumbler::DOWN)) {
			r_b.tumb.reset(); // Встаёт с места куклы — не доской из позы неваляшки
			r_b.rise_end = p_now + _ticks(r_b.tumb.rise_time);
			_emit(EVENT_RISE, p_h);
		}
	}
	if (r_b.rig.is_valid()) {
		r_b.anim.step(**r_b.rig, p_dt, r_b.view_speed); // Скорость вдоль торса прошлого тика
	}
	r_b.arms.step(p_dt);
	if (r_b.link_state == LINK_ON || r_b.link_state == LINK_LAND) {
		_link_move(p_h, r_b, p_body, fx, p_now, p_dt);
		return;
	}
	_zone_tick(r_b, p_body);
	if (r_b.ragdoll && r_b.move == MOVE_FLY && _follow_ragdoll(p_h, r_b, p_body, fx, p_now)) {
		return; // Сбит лётом: тело тика — в тазу куклы
	}
	const bool open = _open(r_b); // Снаружи летит любой профиль и не садится (enemy_bodies_open.cpp)
	if (r_b.move == MOVE_WALK && (r_b.flight == FLIGHT_ALWAYS || open) && !r_b.ragdoll) {
		_take_off(p_h, r_b, p_body); // Летает всегда — с первого тика, и без сетки (висит до неё)
	}
	if (r_b.move == MOVE_FLY) { // Летит (enemy_bodies_flight.cpp); тяжесть вернулась — садится и идёт (летает всегда — нет)
		if (r_b.flight == FLIGHT_ALWAYS || open || (_grid_ok(r_b) && r_b.zero_g)) {
			_tick_fly(p_h, r_b, p_body, fx, p_now, p_dt);
			return;
		}
		_land(r_b, p_body, p_now);
	}
	const Space &sp = spaces[r_b.space]; // Пространство на начало тика (правило пола меняет его после шага)
	Vector3 want; // Мир
	Vector3 backoff; // Уступка точкам приоритета (мир), не входит в want
	bool ghost = false;
	uint8_t st = EnemyWorld::AGENT_IDLE;
	bool has_goal = false;
	Vector3 goal; // Пространство тела
	_brain(p_h, r_b, p_body, fx, p_now);
	if (_nav_ok(r_b)) {
		EnemyWorld *c = _crowd(r_b);
		if (r_b.moving) {
			has_goal = true;
			goal = sp.inv.xform(r_b.world);
		}
		const Vector3 w = c->agent_velocity(r_b.crowd); // По входам на начало тика
		st = (uint8_t)c->agent_state(r_b.crowd);
		const int at_link = st == EnemyWorld::AGENT_LINK ? c->agent_link(r_b.crowd) : -1;
		// Переспросить путь: толпа хочет; у входа закрытой связи; связь закрылась / открылась (стоящие)
		const bool repath = c->agent_wants_path(r_b.crowd) || (links.valid(at_link) && links.closed(at_link)) ||
				(r_b.path_epoch != nav_epoch && (st == EnemyWorld::AGENT_HOLD || st == EnemyWorld::AGENT_LINK));
		if (has_goal && repath && (p_now + (uint64_t)r_b.slot) % PATH_SLOTS == 0) {
			r_b.path_from = sp.inv.xform(p_body->get_global_position());
			r_b.goal = goal;
			r_b.path_requests++;
			r_b.path_epoch = nav_epoch;
			_emit(EVENT_PATH, p_h);
		}
		want = sp.xf.basis.xform(w);
		backoff = sp.xf.basis.xform(c->agent_backoff(r_b.crowd));
		ghost = c->agent_ghost(r_b.crowd);
	}
	_ghost_tick(p_h, r_b, p_body, ghost);
	if (st == EnemyWorld::AGENT_LINK && has_goal) {
		_link_wait(p_h, r_b, p_body, p_now, p_dt); // Ушёл на связь — двигается со следующего тика
	} else if (r_b.link_state == LINK_WAIT) {
		r_b.link_state = LINK_NONE;
		r_b.link = -1;
	}
	const Vector3 pos0 = p_body->get_global_position();
	const Vector3 look = r_b.moving ? r_b.world : r_b.face;
	const bool hold = st == EnemyWorld::AGENT_HOLD; // Стоит в толпе — лицом к цели, не по толчкам соседей
	Vector3 face = (r_b.moving && !hold && want.length() > FACE_MOVE_SPEED) ? want : look - pos0;
	if (r_b.link_state != LINK_NONE && links.valid(r_b.link)) {
		face = spaces[0].xf.xform(links.end(r_b.link)) - pos0; // У входа связи — лицом к её концу (связи — корабль)
	}
	_update_tier(r_b, pos0);
	Vector3 vel;
	if (r_b.tier == TIER_FAR) {
		vel = _move_far(r_b, p_body, want, backoff, face, p_dt);
	} else if (_rest(r_b, p_body, want + backoff, st, p_now)) {
		rest_count++;
		r_b.backoff = Vector3();
		_lag(r_b, 0.0f, p_dt);
		_turn(r_b, p_body, face, r_b.up, p_dt);
	} else {
		_move_near(r_b, p_body, want, backoff, face, p_dt);
		if (_follow_floor(p_h, r_b, p_body, p_now)) { // Пространство сменилось: цель и система — нового
			fx = r_b.frame_last;
			goal = spaces[r_b.space].inv.xform(r_b.world);
		}
		vel = p_body->get_real_velocity();
		Area3D *zone = Object::cast_to<Area3D>(ObjectDB::get_instance(r_b.zone_id));
		if (zone != nullptr && zone->has_overlapping_bodies()) {
			_emit(EVENT_ITEMS, p_h);
		}
	}
	r_b.want_speed = (want + backoff).length(); // Предметы у ног толкает и пятясь
	r_b.state = st;
	// Полёт: без тяжести не на полу (тиков подряд), путь лётом до цели, взлёт — со следующего тика
	const bool off_floor = r_b.tier == TIER_NEAR && !p_body->is_on_floor();
	r_b.air_ticks = (r_b.zero_g && r_b.link_state == LINK_NONE && off_floor) ? r_b.air_ticks + 1 : 0;
	if (r_b.landing && (!off_floor || p_now >= r_b.fall_end)) {
		r_b.landing = false;
	}
	r_b.fly_dist = -1.0f;
	if (r_b.zero_g && r_b.moving && !r_b.point_set && _grid_ok(r_b)) {
		r_b.fly_dist = _fields(r_b.space)->field_dist((int64_t)r_b.target, spaces[r_b.space].inv.xform(p_body->get_global_position() + r_b.up * CENTER_H));
	}
	if (r_b.move == MOVE_WALK && _wants_fly(r_b, p_body, p_now)) {
		_take_off(p_h, r_b, p_body);
	}
	_publish(r_b, p_body, fx, vel, goal, has_goal, p_now);
}

// Конец тика тела: вход толпе, поза и шаг визуалу, поза тика сети, счётчик яруса.
void EnemyBodies::_publish(Body &r_b, CharacterBody3D *p_body, const Transform3D &p_fx, const Vector3 &p_vel, const Vector3 &p_goal, bool p_has_goal, uint64_t p_now) {
	const Vector3 pos = p_body->get_global_position();
	EnemyWorld *c = _crowd(r_b);
	if (c != nullptr && r_b.crowd >= 0) {
		c->agent_commit(r_b.crowd, spaces[r_b.space].inv.xform(pos), p_goal, p_has_goal, r_b.stop_dist, r_b.speed);
	}
	const Basis torso = p_fx.basis * Basis(UP_AXIS, r_b.yaw);
	r_b.view_speed = p_vel.dot(torso.xform(Vector3(0.0f, 0.0f, -1.0f)));
	r_b.net_tick = (int64_t)p_now;
	r_b.net_pos = p_fx.affine_inverse().xform(pos);
	_lean_input(r_b);
	if (views.is_valid() && r_b.view >= 0) { // Визуалу — в системе пространства (кадр ставит позой кадра системы)
		views->view_commit(r_b.view, Transform3D(r_b.tumb.basis() * Basis(UP_AXIS, r_b.yaw), r_b.net_pos + r_b.tumb.sway()), r_b.lag_curr, r_b.space);
		_view_anim(r_b);
	}
	tier_counts[r_b.tier]++;
}

// Система тела: подвижное пространство — его поза этого тика; корабль — мир.
Transform3D EnemyBodies::_frame_xform(const Body &p_b) const {
	if (p_b.space >= (int)spaces.size() || !spaces[p_b.space].frame) {
		return Transform3D();
	}
	return spaces[p_b.space].xf;
}

// Начало тика тела: перенос вместе с системой (FrameBody.carry). Возвращает позу системы этого тика.
Transform3D EnemyBodies::_carry(Body &r_b, CharacterBody3D *p_body) {
	const Transform3D now = _frame_xform(r_b);
	if (now != r_b.frame_last) {
		const Vector3 local = r_b.frame_last.affine_inverse().xform(p_body->get_global_position());
		const Vector3 vel = r_b.frame_last.basis.transposed().xform(p_body->get_velocity());
		p_body->set_global_transform(Transform3D(now.basis, now.xform(local)));
		p_body->set_velocity(now.basis.xform(vel));
		r_b.up = now.basis.get_column(1).normalized();
		p_body->set(SNAME("up_direction"), r_b.up);
		r_b.frame_last = now;
	}
	return now;
}

// Основание неваляшки (мир): базис системы тела в точке качания (над точкой тела) — у хоста и копий одно.
Transform3D EnemyBodies::_tumble_base(const Body &p_b, CharacterBody3D *p_body) const {
	const Basis fb = _frame_xform(p_b).basis;
	return Transform3D(fb, p_body->get_global_position() + fb.xform(p_b.tumb.pivot()));
}

// Поза корня аватара этого тика (мир) — как её покажет кадр при доле 1: система × наклон (вокруг точки качания) × взгляд,
// минус подъём шага.
Transform3D EnemyBodies::_avatar_xf(const Body &p_b, CharacterBody3D *p_body) const {
	const Basis fb = _frame_xform(p_b).basis;
	const Basis basis = fb * p_b.tumb.basis() * Basis(UP_AXIS, p_b.yaw);
	return Transform3D(basis, p_body->get_global_position() + fb.xform(p_b.tumb.sway()) - basis.get_column(1).normalized() * p_b.lag_curr);
}

// Сбит лётом (заголовок «Нокдаун»): тело тика — в тазу куклы (центр — в таз, скорость — таза), без полёта и физики тела;
// мозг оглушён; поза визуалу (вид выключен — позу модели пишет кукла) и сети — как у тела. Таза нет — false (тело — как было).
bool EnemyBodies::_follow_ragdoll(int p_h, Body &r_b, CharacterBody3D *p_body, const Transform3D &p_fx, uint64_t p_now) {
	RigidBody3D *pelvis = Object::cast_to<RigidBody3D>(ObjectDB::get_instance(r_b.follow_id));
	if (pelvis == nullptr || !pelvis->is_inside_tree()) {
		return false;
	}
	p_body->set_global_position(pelvis->get_global_position() - r_b.up * CENTER_H);
	p_body->set_velocity(pelvis->get_linear_velocity());
	_brain(p_h, r_b, p_body, p_fx, p_now); // Оглушён: прицел и очередь сбиты
	r_b.pitch = 0.0f;
	r_b.fly_dist = -1.0f;
	r_b.backoff = Vector3();
	r_b.on_step = false;
	_lag(r_b, 0.0f, tick_dt);
	r_b.want_speed = 0.0f;
	r_b.state = EnemyWorld::AGENT_IDLE;
	_publish(r_b, p_body, p_fx, Vector3(), Vector3(), false, p_now);
	return true;
}

// Сон хит-форм: точка интереса у точки тела (над ногами по верху) или неваляшка тела / рук не в покое. true — хит-тела
// ставятся в позу.
bool EnemyBodies::_wake(Body &r_b, CharacterBody3D *p_body, real_t p_dt) {
	const Vector3 at = p_body->get_global_position() + r_b.up * EnemyWake::CENTER_H;
	const ObjectID ids[3] = { r_b.tumb.hit_id, r_b.arms.tumb[0].hit_id, r_b.arms.tumb[1].hit_id };
	return r_b.wake.update(EnemyWake::interest(at, wake_points), !r_b.tumb.resting() || !r_b.arms.resting(), p_dt, ids, 3);
}

void EnemyBodies::_view_anim(const Body &p_b) {
	const Quaternion tilt[EnemyRig::ARMS] = { p_b.arms.tilt(0), p_b.arms.tilt(1) };
	views->view_anim(p_b.view, p_b.anim, tilt);
}

// Вход наклона (конец тика, заголовок): ход позы тика в системе пространства (net_pos) за тик относительно взгляда
// (EnemyAnim::lean_move), доля скорости полёта. Прошлой позы в этом пространстве нет — 0.
void EnemyBodies::_lean_input(Body &r_b) {
	if (r_b.lean_space == r_b.space) {
		r_b.anim.lean_move(r_b.net_pos - r_b.lean_from, r_b.yaw, tick_dt, r_b.fly_speed);
	} else {
		r_b.anim.lean_input(0.0f, 0.0f);
	}
	r_b.lean_from = r_b.net_pos;
	r_b.lean_space = r_b.space;
}

// Взгляд (мир, по верху тела): −Z торса.
Vector3 EnemyBodies::_forward(const Body &p_b, const Transform3D &p_fx) {
	return (p_fx.basis * Basis(UP_AXIS, p_b.yaw)).xform(Vector3(0.0f, 0.0f, -1.0f));
}

// --- Приоритет игроков ---

void EnemyBodies::set_priority_points(const PackedVector4Array &p_points, const PackedVector3Array &p_vels, const PackedInt32Array &p_spaces) {
	prio_points = p_points;
	prio_vels.clear();
	prio_spaces.clear();
	if (!p_vels.is_empty()) {
		ERR_FAIL_COND_MSG(p_vels.size() != p_points.size(), "EnemyBodies.set_priority_points: velocities must match points (ignored).");
		prio_vels = p_vels;
	}
	if (!p_spaces.is_empty()) {
		ERR_FAIL_COND_MSG(p_spaces.size() != p_points.size(), "EnemyBodies.set_priority_points: spaces must match points (ignored).");
		prio_spaces = p_spaces;
	}
}

void EnemyBodies::body_set_backoff(int p_h, real_t p_radius, real_t p_gap, real_t p_gain, real_t p_speed) {
	ERR_FAIL_COND(!_valid(p_h));
	Body &b = bodies[p_h];
	b.bo_radius = p_radius;
	b.bo_gap = p_gap;
	b.bo_gain = p_gain;
	b.bo_speed = p_speed;
	_set_backoff_agent(b);
}

Vector3 EnemyBodies::body_backoff(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), Vector3());
	return bodies[p_h].backoff;
}

bool EnemyBodies::body_ghost(int p_h) const {
	ERR_FAIL_COND_V(!_valid(p_h), false);
	return bodies[p_h].ghost;
}

// Точки тика — толпам всех пространств в их системе (касание — по позам: точка в чужом пространстве теснит так же),
// кроме точек самого пространства (владелец — его номер: в кабине своя кабина не теснит); скорости — в осях системы.
void EnemyBodies::_priority_to_spaces() {
	const int n = prio_points.size();
	const bool moving = !prio_vels.is_empty();
	const bool owned = !prio_spaces.is_empty();
	for (uint32_t si = 0; si < spaces.size(); si++) {
		Space &s = spaces[si];
		if (!s.crowd.is_valid()) {
			continue;
		}
		prio_local.resize(n);
		Vector4 *w = prio_local.ptrw();
		Vector3 *wv = nullptr;
		if (moving) {
			prio_local_v.resize(n);
			wv = prio_local_v.ptrw();
		}
		int k = 0;
		for (int i = 0; i < n; i++) {
			if (owned && prio_spaces[i] == (int)si) {
				continue;
			}
			const Vector4 &p = prio_points[i];
			const Vector3 q = s.inv.xform(Vector3(p.x, p.y, p.z));
			w[k] = Vector4(q.x, q.y, q.z, p.w);
			if (moving) {
				wv[k] = s.inv.basis.xform(prio_vels[i]);
			}
			k++;
		}
		if (k < n) {
			prio_local.resize(k);
			if (moving) {
				prio_local_v.resize(k);
			}
		}
		if (moving) {
			s.crowd->set_priority_points(prio_local, prio_local_v);
		} else {
			s.crowd->set_priority_points(prio_local);
		}
	}
}

// Числа уступки — агенту толпы тела (после agent_add: тело сменило пространство — агент новый).
void EnemyBodies::_set_backoff_agent(const Body &p_b) {
	EnemyWorld *c = _crowd(p_b);
	if (c != nullptr && p_b.crowd >= 0) {
		c->agent_set_backoff(p_b.crowd, p_b.bo_radius, p_b.bo_gap, p_b.bo_gain, p_b.bo_speed);
	}
}

// Призрак: исключения пар с живыми телами ходоков ближе GHOST_R (новые — сразу), дальше GHOST_R + GHOST_HYST и пропавшие
// (тело удалено или ручка занята другим) — сняты; не призрак — сняты все. Исключения — только свои (тело призрака).
void EnemyBodies::_ghost_tick(int p_h, Body &r_b, CharacterBody3D *p_body, bool p_on) {
	r_b.ghost = p_on;
	if (!p_on && r_b.ghost_rid.is_empty()) {
		return;
	}
	PhysicsServer3D *ps = PhysicsServer3D::get_singleton();
	const RID self = p_body->get_rid();
	const Vector3 pos = p_body->get_global_position();
	const real_t keep2 = (GHOST_R + GHOST_HYST) * (GHOST_R + GHOST_HYST);
	for (uint32_t i = 0; i < r_b.ghost_rid.size();) {
		bool drop = !p_on;
		if (!drop) {
			const int o = r_b.ghost_h[i];
			const Body *ob = (o >= 0 && o < (int)bodies.size()) ? &bodies[o] : nullptr;
			Node3D *on = (ob != nullptr && ob->used && !ob->dead && ob->body_id == r_b.ghost_id[i]) ? Object::cast_to<Node3D>(ObjectDB::get_instance(ob->body_id)) : nullptr;
			drop = on == nullptr || on->get_global_position().distance_squared_to(pos) > keep2;
		}
		if (drop) {
			ps->body_remove_collision_exception(self, r_b.ghost_rid[i]);
			r_b.ghost_h.remove_at_unordered(i);
			r_b.ghost_id.remove_at_unordered(i);
			r_b.ghost_rid.remove_at_unordered(i);
		} else {
			i++;
		}
	}
	if (!p_on) {
		return;
	}
	const real_t near2 = GHOST_R * GHOST_R;
	for (uint32_t h = 0; h < bodies.size(); h++) {
		const Body &ob = bodies[h];
		if ((int)h == p_h || !ob.used || ob.dead || r_b.ghost_h.find((int)h) >= 0) {
			continue;
		}
		CharacterBody3D *other = Object::cast_to<CharacterBody3D>(ObjectDB::get_instance(ob.body_id));
		if (other == nullptr || !other->is_inside_tree() || other->get_global_position().distance_squared_to(pos) > near2) {
			continue;
		}
		ps->body_add_collision_exception(self, other->get_rid());
		r_b.ghost_h.push_back((int)h);
		r_b.ghost_id.push_back(ob.body_id);
		r_b.ghost_rid.push_back(other->get_rid());
	}
}

// Шаг скорости тела (горизонталь, мир): своя скорость — скорость тела без уступки прошлого тика (уступку упёрли — к
// точке своя не едет), к желаемой с разгоном ACCEL; ход к точкам приоритета снят сразу (без разгона); плюс уступка этого
// тика без разгона.
Vector3 EnemyBodies::_own_step(Body &r_b, const Vector3 &p_v_h, const Vector3 &p_want_h, const Vector3 &p_backoff_h, real_t p_dt) {
	Vector3 own = _clip_against(p_v_h - r_b.backoff, r_b.backoff);
	own = _clip_against(own.move_toward(p_want_h, ACCEL * p_dt), p_backoff_h);
	r_b.backoff = p_backoff_h;
	return own + p_backoff_h;
}

// Составляющая p_v против p_away снята (p_away — нуль: как есть).
Vector3 EnemyBodies::_clip_against(const Vector3 &p_v, const Vector3 &p_away) {
	const real_t l2 = p_away.length_squared();
	if (l2 < 1e-8f) {
		return p_v;
	}
	const real_t d = p_v.dot(p_away);
	return d < 0.0f ? p_v - p_away * (d / l2) : p_v;
}

// --- Мозг (WalkerBrain) ---

int EnemyBodies::_player_index(ObjectID p_id) const {
	if (p_id.is_null()) {
		return -1;
	}
	for (uint32_t i = 0; i < players_id.size(); i++) {
		if (players_id[i] == p_id) {
			return (int)i;
		}
	}
	return -1;
}

bool EnemyBodies::_player_alive(int p_i) const {
	return p_i >= 0 && players_alive[p_i] != 0;
}

// Цель (заголовок): ближайший живой игрок по ту же сторону обшивки (тело снаружи — сторона 1), нет такого — ближайший;
// сторон в снимке нет — ближайший.
int EnemyBodies::_pick(const Body &p_b, const Vector3 &p_pos) const {
	const bool sides = !players_side.is_empty();
	const uint8_t mine = _open(p_b) ? 1 : 0;
	int best = -1;
	int any = -1;
	real_t best_d = (real_t)Math::INF;
	real_t any_d = (real_t)Math::INF;
	for (int i = 0; i < players_pos.size(); i++) {
		if (!_player_alive(i)) {
			continue;
		}
		const real_t d = players_pos[i].distance_squared_to(p_pos);
		if (d < any_d) {
			any_d = d;
			any = i;
		}
		if (sides && players_side[i] != mine) {
			continue;
		}
		if (d < best_d) {
			best_d = d;
			best = i;
		}
	}
	return best >= 0 ? best : any;
}

// Цель ближе REACH (по горизонтали верха тела) и в секторе перед взглядом.
bool EnemyBodies::_in_reach(const Body &p_b, CharacterBody3D *p_body, const Transform3D &p_fx, const Vector3 &p_target) const {
	if (p_b.move == MOVE_FLY) {
		return _in_reach_fly(p_b, p_body, p_fx, p_target); // Объёмная (enemy_bodies_flight.cpp)
	}
	const Vector3 up = p_b.up;
	Vector3 d = p_target - p_body->get_global_position();
	const real_t dh = d.dot(up);
	if (Math::abs(dh) > REACH_UP) {
		return false; // Цель выше / ниже досягаемости
	}
	d -= up * dh;
	if (d.length() > REACH) {
		return false;
	}
	return d.length() < 0.05f || _forward(p_b, p_fx).dot(d.normalized()) >= Math::cos(Math::deg_to_rad(SECTOR_DEG));
}

uint64_t EnemyBodies::_ticks(real_t p_s) {
	return (uint64_t)Math::round(p_s * (real_t)Engine::get_singleton()->get_physics_ticks_per_second());
}

void EnemyBodies::_brain(int p_h, Body &r_b, CharacterBody3D *p_body, const Transform3D &p_fx, uint64_t p_now) {
	r_b.away = false;
	if (r_b.tumb.staggered() || p_now < r_b.rise_end) { // Оглушён (или встаёт куклой): замах и очередь сбиты, стоит (и у точки пробы)
		r_b.brain = BRAIN_STAGGER;
		r_b.moving = false;
		return;
	}
	if (r_b.brain == BRAIN_STAGGER) {
		r_b.brain = BRAIN_IDLE;
		r_b.moving = r_b.point_set; // Точка пробы — снова к ней
		r_b.too_close = false; // Отход дальнего боя — заново по видимости (срок без продвижения не шёл в оглушении)
		r_b.backing = false;
	}
	if (r_b.point_set) {
		return;
	}
	int ti = _player_index(r_b.target); // Нет в снимке (игрок отключился) — цели нет
	if (ti < 0) {
		r_b.target = ObjectID();
	}
	if (p_now >= r_b.next_pick || !_player_alive(ti)) {
		r_b.next_pick = p_now + PICK_TICKS;
		ti = _pick(r_b, p_body->get_global_position());
		r_b.target = ti >= 0 ? players_id[ti] : ObjectID();
	}
	if (r_b.fire_max > 0.0f) {
		_brain_fire(p_h, r_b, p_body, ti, p_now); // Дальний бой
		return;
	}
	switch (r_b.brain) {
		case BRAIN_IDLE: {
			r_b.moving = false;
			if (ti >= 0) {
				r_b.brain = BRAIN_CHASE;
			}
		} break;
		case BRAIN_CHASE: {
			if (ti < 0) {
				r_b.brain = BRAIN_IDLE;
				r_b.moving = false;
				return;
			}
			r_b.moving = true;
			r_b.world = players_pos[ti];
			r_b.stop_dist = STRIKE_STOP;
			if (_in_reach(r_b, p_body, p_fx, players_pos[ti])) {
				r_b.brain = BRAIN_WINDUP;
				r_b.state_end = p_now + _ticks(r_b.windup_s);
				r_b.shots_left = MAX(r_b.shots, 1);
				r_b.moving = false;
				_emit(EVENT_ACTION, p_h); // Ближний бой: клип замаха — с начала замаха
			}
		} break;
		case BRAIN_WINDUP: {
			r_b.moving = false;
			if (ti >= 0) {
				r_b.face = players_pos[ti];
			}
			_strike_tick(p_h, r_b, p_now);
		} break;
		case BRAIN_RECOVER: {
			r_b.moving = false;
			if (ti >= 0) {
				r_b.face = players_pos[ti];
			}
			if (p_now >= r_b.state_end) {
				r_b.brain = ti >= 0 ? BRAIN_CHASE : BRAIN_IDLE;
			}
		} break;
	}
}

// Конец замаха и очереди: удар (EVENT_STRIKE; дальний бой — первый выстрел очереди с клипом действия); ещё есть — следующий
// через shot_gap_s, нет — восстановление recover_s.
void EnemyBodies::_strike_tick(int p_h, Body &r_b, uint64_t p_now) {
	if (p_now < r_b.state_end) {
		return;
	}
	if (r_b.fire_max > 0.0f && r_b.shots_left >= MAX(r_b.shots, 1)) {
		_emit(EVENT_ACTION, p_h);
	}
	r_b.strikes++;
	_emit(EVENT_STRIKE, p_h);
	r_b.shots_left--;
	if (r_b.shots_left > 0) {
		r_b.state_end = p_now + MAX(_ticks(r_b.shot_gap_s), (uint64_t)1);
		return;
	}
	r_b.brain = BRAIN_RECOVER;
	r_b.state_end = p_now + _ticks(r_b.recover_s);
}

// Дальний бой (заголовок): дальность — центр к центру; видимость — луч раз в SEE_TICKS (новая цель — сразу) и свежий
// в момент решения «прицел». Видимость важнее дистанции: не видит — подлёт до видимости (без пола в минимальную
// дальность); видит не ближе fire_min — встаёт и стреляет; видит ближе — отход, пока видит (кроме прицела и очереди).
// Отход спрятал цель или не уводит дальше (теснота) — защёлка «вблизи»: возврат до видимости и огонь с этого места без
// отхода; снимается другой целью, сменой пространства, уходом цели от места защёлки дальше CLOSE_HOLD_MOVE.
void EnemyBodies::_brain_fire(int p_h, Body &r_b, CharacterBody3D *p_body, int p_ti, uint64_t p_now) {
	const bool has = p_ti >= 0;
	real_t d = 0.0f;
	if (r_b.fire_space != r_b.space) { // Другое пространство (портал, проём лифта) — отход и защёлка заново
		r_b.fire_space = r_b.space;
		r_b.too_close = false;
		r_b.backing = false;
		r_b.close_lock = false;
	}
	if (has) {
		r_b.world = players_pos[p_ti];
		r_b.face = players_pos[p_ti];
		if (r_b.seen_id != r_b.target || (p_now + (uint64_t)r_b.slot) % SEE_TICKS == 0) {
			r_b.seen = _sees(r_b, p_body, p_ti);
			r_b.seen_id = r_b.target;
		}
		d = _fire_dist(r_b, p_body, p_ti);
		const Vector3 tl = spaces[r_b.space].inv.xform(players_pos[p_ti]); // Цель в координатах пространства тела
		if (r_b.close_lock && (r_b.close_id != r_b.target || tl.distance_to(r_b.close_at) > CLOSE_HOLD_MOVE)) {
			r_b.close_lock = false; // Другая цель или цель ушла от места защёлки — дистанция снова в силе
		}
		auto lock = [&]() {
			r_b.too_close = false;
			r_b.backing = false;
			r_b.close_lock = true;
			r_b.close_id = r_b.target;
			r_b.close_at = tl;
		};
		const bool aiming = r_b.brain == BRAIN_WINDUP; // Прицел и очередь доводятся до конца: отхода в них нет
		if (r_b.too_close) {
			if (!r_b.seen) {
				if (aiming) {
					r_b.too_close = false; // Цель ушла за укрытие не из-за отхода — после очереди подлёт до видимости
					r_b.backing = false;
				} else {
					lock(); // Отход увёл за укрытие — вернуться до видимости и стрелять вблизи
				}
			} else if (d >= r_b.fire_min) {
				r_b.too_close = false; // Видит не ближе минимальной — встаёт и стреляет (снос торможения — ещё отход)
			} else if (aiming || d > r_b.back_d + BACK_GAIN) {
				r_b.back_d = d; // Отход уводит дальше (или ещё не начат) — срок без продвижения заново
				r_b.back_end = p_now + _ticks(BACK_STALL_S);
			} else if (p_now >= r_b.back_end) {
				lock(); // Отход не уводит дальше (стена, кабина за спиной, цель догоняет) — стрелять вблизи
			}
		} else if (r_b.backing && !r_b.seen && !aiming) {
			lock(); // Снос торможения после отхода увёл за укрытие — вернуться до видимости и стрелять вблизи
		} else if (r_b.seen && d < r_b.fire_min && !r_b.close_lock) {
			r_b.too_close = true; // Видит ближе минимальной — отход, пока видит
			r_b.backing = true;
			r_b.back_d = d;
			r_b.back_end = p_now + _ticks(BACK_STALL_S);
		}
	} else {
		r_b.too_close = false;
		r_b.backing = false;
		r_b.close_lock = false;
		r_b.seen = false;
		r_b.seen_id = ObjectID();
	}
	// Точка остановки хода (подлёт / отход): не видит — вплотную (FLY_STOP; в тело игрока не входит — уступка
	// EnemyBackoff), отход — внутри порога минимальной (+ FIRE_STOP_IN: проходит её с ходом, к концу медленнее)
	const real_t blind_stop = FLY_STOP;
	const real_t back_stop = r_b.fire_min + FIRE_STOP_IN;
	// Встать к прицелу — только в свободной клетке сетки полёта пространства тела (корабль, снаружи — вне коробки свободно):
	// в занятой (след хода кабины лифта у проёма, геометрия) — дальше к цели, вплотную (кабина не упрётся в висящего стрелка)
	const bool free_here = !_grid_ok(r_b) || _fields(r_b.space)->get_grid()->is_free(spaces[r_b.space].inv.xform(p_body->get_global_position() + r_b.up * CENTER_H));
	// Прицел: висит, лицом и наклоном к цели; очередь — первый выстрел в конце прицела
	auto windup = [&]() {
		r_b.brain = BRAIN_WINDUP;
		r_b.state_end = p_now + _ticks(r_b.windup_s);
		r_b.shots_left = MAX(r_b.shots, 1);
		r_b.moving = false;
		r_b.away = false;
		r_b.backing = false; // Встал с видимостью — отход кончился
	};
	switch (r_b.brain) {
		case BRAIN_IDLE: {
			r_b.moving = false;
			if (has) {
				r_b.brain = BRAIN_CHASE;
			}
		} break;
		case BRAIN_CHASE: {
			if (!has) {
				r_b.brain = BRAIN_IDLE;
				r_b.moving = false;
				return;
			}
			// Подлёт по пути сетки, пока дальше желаемой или не видна; ближе с видимостью (не ближе минимальной или под
			// защёлкой «вблизи») — останавливается, прицел — когда встал (ход до прицела не уводит за укрытие). Точка
			// остановки с видимостью — внутри порога (желаемая − FIRE_STOP_IN, не ближе минимальной): подлёт слабеет к ней,
			// порог желаемой проходит с ходом, а не замирает у него
			const bool stop = !r_b.too_close && r_b.seen && d <= r_b.fire_want && free_here;
			r_b.away = r_b.too_close;
			r_b.moving = !r_b.too_close && !stop;
			r_b.stop_dist = r_b.too_close ? back_stop : (r_b.seen && free_here ? MAX(r_b.fire_want - FIRE_STOP_IN, r_b.fire_min) : blind_stop);
			if (stop && p_body->get_velocity().length() < STILL_SPEED) {
				r_b.seen = _sees(r_b, p_body, p_ti);
				if (r_b.seen) {
					windup();
				}
			}
		} break;
		case BRAIN_WINDUP: {
			r_b.moving = false;
			_strike_tick(p_h, r_b, p_now);
		} break;
		case BRAIN_RECOVER: {
			// Перезарядка: видит ближе минимальной (без защёлки) — отход; дальше максимальной или не видна — подлёт; иначе
			// висит
			r_b.away = has && r_b.too_close;
			r_b.moving = has && !r_b.too_close && (!r_b.seen || d > r_b.fire_max || !free_here);
			r_b.stop_dist = r_b.too_close ? back_stop : (r_b.seen && free_here ? r_b.fire_max : blind_stop);
			if (p_now < r_b.state_end) {
				break;
			}
			if (!has) {
				r_b.brain = BRAIN_IDLE;
				r_b.moving = false;
				r_b.away = false;
				break;
			}
			const bool band = !r_b.too_close && (d >= r_b.fire_min || r_b.close_lock) && d <= r_b.fire_max && free_here;
			if (band && r_b.seen && p_body->get_velocity().length() >= STILL_SPEED) {
				break; // В полосе с видимостью ещё тормозит — прицел, когда встанет
			}
			r_b.brain = BRAIN_CHASE;
			if (band) {
				r_b.seen = _sees(r_b, p_body, p_ti);
				if (r_b.seen) {
					windup(); // В полосе огня с видимостью — снова прицел
				}
			}
		} break;
	}
}

// Цель видна (заголовок): дул нет — луч по слою мира от центра тела к центру цели; есть — линии всех дул (поза покоя,
// взгляд на цель вокруг верха системы — как тело встанет к выстрелу) до центра цели свободны.
bool EnemyBodies::_sees(const Body &p_b, CharacterBody3D *p_body, int p_ti) const {
	PhysicsDirectSpaceState3D *ss = p_body->get_world_3d()->get_direct_space_state();
	const Vector3 pos = p_body->get_global_position();
	const Vector3 to = players_pos[p_ti] + p_b.up * CENTER_H;
	if (p_b.muzzles.is_empty()) {
		return _line_free(p_b, p_body, ss, pos + p_b.up * CENTER_H, to);
	}
	const Basis sys = _frame_xform(p_b).basis;
	Vector3 f = to - (pos + p_b.up * CENTER_H);
	f -= p_b.up * f.dot(p_b.up);
	real_t yaw = p_b.yaw;
	if (f.length_squared() > 1e-4f) {
		const Vector3 fl = sys.xform_inv(f);
		yaw = Math::atan2(-fl.x, -fl.z);
	}
	const Basis look = sys * Basis(UP_AXIS, yaw);
	for (int i = 0; i < p_b.muzzles.size(); i++) {
		if (!_line_free(p_b, p_body, ss, pos + look.xform(p_b.muzzles[i]), to)) {
			return false;
		}
	}
	return true;
}

// Линия от p_from до p_to свободна по слою мира: свип сферы видимости тела (радиус снаряда; начало в стене — закрыта),
// без неё — луч.
bool EnemyBodies::_line_free(const Body &p_b, CharacterBody3D *p_body, PhysicsDirectSpaceState3D *p_space, const Vector3 &p_from, const Vector3 &p_to) const {
	if (p_b.sight_shape.is_valid() && p_b.sight_r > 0.0f) {
		PhysicsDirectSpaceState3D::ShapeParameters q;
		q.shape_rid = p_b.sight_shape;
		q.transform = Transform3D(Basis(), p_from);
		q.motion = p_to - p_from;
		q.collision_mask = FLOOR_LAYER;
		q.exclude.insert(p_body->get_rid());
		real_t safe = 1.0f;
		real_t unsafe = 1.0f;
		p_space->cast_motion(q, safe, unsafe);
		return safe >= 1.0f;
	}
	PhysicsDirectSpaceState3D::RayParameters rq;
	rq.from = p_from;
	rq.to = p_to;
	rq.collision_mask = FLOOR_LAYER;
	rq.exclude.insert(p_body->get_rid());
	PhysicsDirectSpaceState3D::RayResult hit;
	return !p_space->intersect_ray(rq, hit);
}

// Дальность огня: центр тела к центру цели (= ноги к ногам).
real_t EnemyBodies::_fire_dist(const Body &p_b, CharacterBody3D *p_body, int p_ti) const {
	(void)p_b;
	return players_pos[p_ti].distance_to(p_body->get_global_position());
}

// --- Движение ---

void EnemyBodies::_update_tier(Body &r_b, const Vector3 &p_pos) {
	if (tier_override >= 0) {
		r_b.tier = (uint8_t)tier_override;
		return;
	}
	// Летящему дальний ярус — по сетке полёта; падающему после полёта — ближний до пола
	const bool far_ok = r_b.move == MOVE_FLY ? _grid_ok(r_b) : (_nav_ok(r_b) && !r_b.landing);
	if (!far_ok || players_pos.is_empty()) {
		r_b.tier = TIER_NEAR;
		return;
	}
	real_t d = (real_t)Math::INF;
	for (int i = 0; i < players_pos.size(); i++) {
		d = MIN(d, p_pos.distance_to(players_pos[i]));
	}
	if (r_b.tier == TIER_NEAR && d > NEAR_R + TIER_HYST) {
		r_b.tier = TIER_FAR;
	} else if (r_b.tier == TIER_FAR && d < NEAR_R) {
		r_b.tier = TIER_NEAR;
	}
}

// Покой: стоящий (толпа IDLE / HOLD) на полу без своей и желаемой скорости не зовёт move_and_slide — поза та же;
// раз в REST_CHECK_TICKS (со сдвигом по слоту) — полный шаг: пол на месте, флаги пола свежие. Желаемая скорость
// (идти, расталкивание при пересечении) — сразу полный расчёт.
bool EnemyBodies::_rest(const Body &p_b, CharacterBody3D *p_body, const Vector3 &p_want, uint8_t p_state, uint64_t p_now) {
	if (p_state != EnemyWorld::AGENT_IDLE && p_state != EnemyWorld::AGENT_HOLD) {
		return false;
	}
	if (p_b.on_step || p_want.length() >= REST_SPEED || p_body->get_velocity().length() >= REST_SPEED || !p_body->is_on_floor()) {
		return false;
	}
	return (p_now + (uint64_t)p_b.slot) % REST_CHECK_TICKS != 0;
}

// WalkerMover.tick: горизонтальная скорость к желаемой с разгоном ACCEL (плюс уступка — _own_step), гравитация вдоль
// верха тела, move_and_slide; шаг на ступень с пола или в тик после принятого шага; взгляд.
void EnemyBodies::_move_near(Body &r_b, CharacterBody3D *p_body, const Vector3 &p_want, const Vector3 &p_backoff, const Vector3 &p_face, real_t p_dt) {
	const Vector3 up = r_b.up;
	const Vector3 v = p_body->get_velocity();
	Vector3 v_up = up * v.dot(up);
	const Vector3 want_h = p_want - up * p_want.dot(up);
	const Vector3 backoff_h = p_backoff - up * p_backoff.dot(up);
	const Vector3 v_h = _own_step(r_b, v - v_up, want_h, backoff_h, p_dt);
	if (p_body->is_on_floor()) {
		v_up = Vector3();
	} else {
		v_up -= up * r_b.jump_gravity * p_dt;
	}
	p_body->set_velocity(v_h + v_up);
	const bool grounded = p_body->is_on_floor();
	p_body->move_and_slide();
	real_t rise = 0.0f;
	if (grounded || r_b.on_step) {
		rise = _try_step(p_body, (want_h + backoff_h) * p_dt, up, p_body->get_collision_mask() & ~ITEM_LAYER, r_b.on_step);
	}
	r_b.on_step = rise > 0.0f;
	_lag(r_b, rise, p_dt);
	_turn(r_b, p_body, p_face, up, p_dt);
}

// FAR: без физики — шаг по сетке навигации (точка сетки по вертикали, EnemyWorld.column), тот же разгон и взгляд.
Vector3 EnemyBodies::_move_far(Body &r_b, CharacterBody3D *p_body, const Vector3 &p_want, const Vector3 &p_backoff, const Vector3 &p_face, real_t p_dt) {
	const Vector3 up = r_b.up;
	const Vector3 v = p_body->get_velocity();
	const Vector3 want_h = p_want - up * p_want.dot(up);
	const Vector3 v_h = _own_step(r_b, v - up * v.dot(up), want_h, p_backoff - up * p_backoff.dot(up), p_dt);
	const Vector3 next = p_body->get_global_position() + v_h * p_dt;
	EnemyWorld *c = _crowd(r_b);
	const Space &sp = spaces[r_b.space];
	const Vector3 on = c->column(sp.inv.xform(next), r_b.hint);
	r_b.hint = c->get_column_poly();
	p_body->set_global_position(sp.xf.xform(on));
	p_body->set_velocity(v_h);
	r_b.on_step = false;
	_lag(r_b, 0.0f, p_dt);
	_turn(r_b, p_body, p_face, up, p_dt);
	return v_h;
}

// Подъём шага визуал догоняет плавно: отставание гаснет за STEP_HALFLIFE (WalkerMover).
void EnemyBodies::_lag(Body &r_b, real_t p_rise, real_t p_dt) {
	r_b.lag_prev = r_b.lag_curr;
	r_b.lag_curr = _damp(r_b.lag_curr, 0.0f, STEP_HALFLIFE, p_dt) + p_rise;
}

void EnemyBodies::_turn(Body &r_b, CharacterBody3D *p_body, const Vector3 &p_face, const Vector3 &p_up, real_t p_dt) {
	const Vector3 f = p_face - p_up * p_face.dot(p_up);
	if (f.length_squared() > 1e-4f) {
		const Vector3 fl = p_body->get_global_basis().inverse().xform(f);
		r_b.yaw = Math::rotate_toward(r_b.yaw, (real_t)Math::atan2(-fl.x, -fl.z), TURN_RATE * p_dt);
	}
}

// SyncMath.damp_float.
real_t EnemyBodies::_damp(real_t p_curr, real_t p_target, real_t p_halflife, real_t p_dt) {
	if (p_dt <= 0.0f) {
		return p_curr;
	}
	if (p_halflife <= 0.0f) {
		return p_target;
	}
	const real_t k = CLAMP(1.0f - Math::exp(-LN2 * p_dt / p_halflife), 0.0f, 1.0f);
	return Math::lerp(p_curr, p_target, k);
}

// --- Шаг на ступень (StepUp; правила — _game/core/move/step_up.gd) ---

// p_stepped — шаг принят прошлым тиком. Шаг ставит тело над кромкой с зазором проверки движения, ход тика (скорость
// погашена стеной) до кромки может не достать: тик после шага без касаний продолжает подъём без условия стены.
real_t EnemyBodies::_try_step(CharacterBody3D *p_body, const Vector3 &p_motion_h, const Vector3 &p_up, uint32_t p_mask, bool p_stepped) {
	const real_t want_len = p_motion_h.length();
	if (want_len < 0.0001f) {
		return 0.0f;
	}
	const Vector3 dir = p_motion_h / want_len;
	const bool touchless = p_stepped && p_body->get_slide_collision_count() == 0;
	if (!touchless && (!p_body->is_on_wall() || !_wall_in_mask(p_body, dir, p_up, p_mask))) {
		return 0.0f; // Нет стены поперёк хода или упёрлись в предмет
	}
	const real_t rest = want_len - p_body->get_position_delta().dot(dir);
	if (rest < 0.001f) {
		return 0.0f;
	}
	PhysicsServer3D::MotionParameters params;
	params.margin = p_body->get_safe_margin();
	_bodies_outside(p_body, p_up, p_mask, params.exclude_bodies);
	return _probe(p_body, params, dir * rest, p_up, p_mask);
}

bool EnemyBodies::_wall_in_mask(CharacterBody3D *p_body, const Vector3 &p_dir, const Vector3 &p_up, uint32_t p_mask) {
	for (int i = 0; i < p_body->get_slide_collision_count(); i++) {
		const PhysicsServer3D::MotionResult r = p_body->get_slide_collision(i);
		const Vector3 n = r.collisions[0].normal;
		if (n.angle_to(p_up) <= p_body->get_floor_max_angle() || n.dot(p_dir) > -0.1f) {
			continue;
		}
		if (PhysicsServer3D::get_singleton()->body_get_collision_layer(r.collisions[0].collider) & p_mask) {
			return true;
		}
	}
	return false;
}

void EnemyBodies::_bodies_outside(CharacterBody3D *p_body, const Vector3 &p_up, uint32_t p_mask, HashSet<RID> &r_out) {
	PhysicsServer3D *ps = PhysicsServer3D::get_singleton();
	if (!query_sphere.is_valid()) {
		query_sphere = ps->sphere_shape_create();
		ps->shape_set_data(query_sphere, QUERY_R);
	}
	PhysicsDirectSpaceState3D *space = p_body->get_world_3d()->get_direct_space_state();
	PhysicsDirectSpaceState3D::ShapeParameters q;
	q.shape_rid = query_sphere;
	q.transform = Transform3D(Basis(), p_body->get_global_position() + p_up * QUERY_UP);
	q.collision_mask = ~p_mask;
	q.exclude.insert(p_body->get_rid());
	PhysicsDirectSpaceState3D::ShapeResult res[32];
	const int n = space->intersect_shape(q, res, 32);
	for (int i = 0; i < n; i++) {
		r_out.insert(res[i].rid);
	}
}

real_t EnemyBodies::_probe(CharacterBody3D *p_body, PhysicsServer3D::MotionParameters &r_params, const Vector3 &p_fwd, const Vector3 &p_up, uint32_t p_mask) {
	PhysicsServer3D::MotionResult res;
	Transform3D t = p_body->get_global_transform();
	// 1. Вверх (потолок ниже STEP_H — сколько есть)
	Vector3 up_m = p_up * STEP_H;
	if (_test(p_body, r_params, t, up_m, res)) {
		up_m = res.travel;
	}
	const real_t lift = up_m.dot(p_up);
	if (lift < 0.01f) {
		return 0.0f;
	}
	t.origin += up_m;
	// 2. Вперёд на остаток хода тика
	Vector3 fwd = p_fwd;
	if (_test(p_body, r_params, t, fwd, res)) {
		fwd = res.travel;
	}
	const Vector3 dir = p_fwd.normalized();
	if (fwd.dot(dir) < 0.001f) {
		return 0.0f;
	}
	t.origin += fwd;
	// 3. Вниз до опоры
	if (!_test(p_body, r_params, t, -p_up * lift, res)) {
		return 0.0f;
	}
	t.origin += res.travel;
	const real_t rise = (t.origin - p_body->get_global_position()).dot(p_up);
	if (rise <= 0.0f || rise > STEP_H) {
		return 0.0f;
	}
	// 4. Пол — поверхность ступени за точкой касания (луч вниз), не нормаль касания с кромкой
	const Vector3 hit_at = res.collisions[0].position + dir * EDGE_AHEAD;
	PhysicsDirectSpaceState3D::RayParameters rq;
	rq.from = hit_at + p_up * EDGE_SPAN;
	rq.to = hit_at - p_up * EDGE_SPAN;
	rq.collision_mask = p_mask;
	rq.exclude.insert(p_body->get_rid());
	PhysicsDirectSpaceState3D::RayResult hit;
	if (!p_body->get_world_3d()->get_direct_space_state()->intersect_ray(rq, hit)) {
		return 0.0f;
	}
	const real_t tread = (hit.position - p_body->get_global_position()).dot(p_up);
	if (tread < MIN_TREAD || tread > STEP_H) {
		return 0.0f;
	}
	if (hit.normal.angle_to(p_up) > p_body->get_floor_max_angle()) {
		return 0.0f;
	}
	p_body->set_global_position(t.origin);
	return rise;
}

bool EnemyBodies::_test(CharacterBody3D *p_body, PhysicsServer3D::MotionParameters &r_params, const Transform3D &p_from, const Vector3 &p_motion, PhysicsServer3D::MotionResult &r_res) {
	r_params.from = p_from;
	r_params.motion = p_motion;
	return PhysicsServer3D::get_singleton()->body_test_motion(p_body->get_rid(), r_params, &r_res);
}

// --- Сеть, счётчики ---

Array EnemyBodies::net_pack() const {
	int64_t t = -1;
	for (uint32_t h = 0; h < bodies.size(); h++) {
		const Body &b = bodies[h];
		if (b.used && !b.dead && b.net_id >= 0) {
			t = MAX(t, b.net_tick);
		}
	}
	PackedInt32Array ids;
	PackedFloat32Array data;
	if (t >= 0) {
		for (uint32_t h = 0; h < bodies.size(); h++) {
			const Body &b = bodies[h];
			if (!b.used || b.dead || b.net_id < 0 || b.net_tick != t) {
				continue;
			}
			ids.push_back(b.net_id);
			data.push_back(b.net_pos.x);
			data.push_back(b.net_pos.y);
			data.push_back(b.net_pos.z);
			data.push_back(b.yaw);
			data.push_back(b.view_speed);
			data.push_back(b.lag_curr);
			data.push_back((float)b.space);
			data.push_back((float)b.move);
			data.push_back(b.pitch);
		}
	}
	Array out;
	out.push_back(t);
	out.push_back(ids);
	out.push_back(data);
	return out;
}

int EnemyBodies::get_body_count() const {
	return (int)(bodies.size() - free_handles.size());
}

int EnemyBodies::get_tier_count(int p_tier) const {
	ERR_FAIL_INDEX_V(p_tier, 2, 0);
	return tier_counts[p_tier];
}

void EnemyBodies::_bind_methods() {
	ClassDB::bind_method(D_METHOD("setup", "crowd", "views", "root"), &EnemyBodies::setup);
	ClassDB::bind_method(D_METHOD("body_add", "body", "item_zone", "view", "slot", "speed", "yaw"), &EnemyBodies::body_add);
	ClassDB::bind_method(D_METHOD("body_remove", "handle"), &EnemyBodies::body_remove);
	ClassDB::bind_method(D_METHOD("body_kill", "handle"), &EnemyBodies::body_kill);
	ClassDB::bind_method(D_METHOD("space_add", "crowd", "frame"), &EnemyBodies::space_add);
	ClassDB::bind_method(D_METHOD("space_add_open", "root"), &EnemyBodies::space_add_open);
	ClassDB::bind_method(D_METHOD("space_set_flight", "space", "fields"), &EnemyBodies::space_set_flight);
	ClassDB::bind_method(D_METHOD("space_set_flow", "space", "velocity", "halflife"), &EnemyBodies::space_set_flow);
	ClassDB::bind_method(D_METHOD("space_is_open", "space"), &EnemyBodies::space_is_open);
	ClassDB::bind_method(D_METHOD("space_set_ready", "space", "ready"), &EnemyBodies::space_set_ready);
	ClassDB::bind_method(D_METHOD("get_space_count"), &EnemyBodies::get_space_count);
	ClassDB::bind_method(D_METHOD("set_floor_spaces", "ids", "spaces"), &EnemyBodies::set_floor_spaces);
	ClassDB::bind_method(D_METHOD("body_space", "handle"), &EnemyBodies::body_space);
	ClassDB::bind_method(D_METHOD("body_teleport", "handle", "space", "world"), &EnemyBodies::body_teleport);
	ClassDB::bind_method(D_METHOD("body_set_space", "handle", "space"), &EnemyBodies::body_set_space);
	ClassDB::bind_method(D_METHOD("get_space_changes"), &EnemyBodies::get_space_changes);
	ClassDB::bind_method(D_METHOD("body_set_point", "handle", "world"), &EnemyBodies::body_set_point);
	ClassDB::bind_method(D_METHOD("body_set_path", "handle", "points", "target", "links"), &EnemyBodies::body_set_path, DEFVAL(PackedInt32Array()));
	ClassDB::bind_method(D_METHOD("body_set_profile", "handle", "jump_impulse", "gravity"), &EnemyBodies::body_set_profile);
	ClassDB::bind_method(D_METHOD("body_link_log", "handle"), &EnemyBodies::body_link_log);
	ClassDB::bind_method(D_METHOD("body_link_state", "handle"), &EnemyBodies::body_link_state);
	ClassDB::bind_method(D_METHOD("body_portal", "handle", "end", "kind", "space"), &EnemyBodies::body_portal);
	ClassDB::bind_method(D_METHOD("body_clear_point", "handle"), &EnemyBodies::body_clear_point);
	ClassDB::bind_method(D_METHOD("get_portal_transits"), &EnemyBodies::get_portal_transits);
	ClassDB::bind_static_method("EnemyBodies", D_METHOD("motion_time", "kind", "a", "b", "walk", "impulse", "gravity"), &EnemyBodies::motion_time);
	ClassDB::bind_static_method("EnemyBodies", D_METHOD("motion_kind", "kind", "a", "b", "impulse", "gravity"), &EnemyBodies::motion_kind);
	ClassDB::bind_method(D_METHOD("set_links", "starts", "ends", "kinds"), &EnemyBodies::set_links);
	ClassDB::bind_method(D_METHOD("body_add_hits", "handle", "hits"), &EnemyBodies::body_add_hits);
	ClassDB::bind_method(D_METHOD("body_set_net_id", "handle", "net_id"), &EnemyBodies::body_set_net_id);
	ClassDB::bind_method(D_METHOD("body_yaw", "handle"), &EnemyBodies::body_yaw);
	ClassDB::bind_method(D_METHOD("body_forward", "handle"), &EnemyBodies::body_forward);
	ClassDB::bind_method(D_METHOD("body_frame_xform", "handle"), &EnemyBodies::body_frame_xform);
	ClassDB::bind_method(D_METHOD("body_state", "handle"), &EnemyBodies::body_state);
	ClassDB::bind_method(D_METHOD("body_brain", "handle"), &EnemyBodies::body_brain);
	ClassDB::bind_method(D_METHOD("body_moving", "handle"), &EnemyBodies::body_moving);
	ClassDB::bind_method(D_METHOD("body_strikes", "handle"), &EnemyBodies::body_strikes);
	ClassDB::bind_method(D_METHOD("body_hits", "handle"), &EnemyBodies::body_hits);
	ClassDB::bind_method(D_METHOD("body_tier", "handle"), &EnemyBodies::body_tier);
	ClassDB::bind_method(D_METHOD("body_want_speed", "handle"), &EnemyBodies::body_want_speed);
	ClassDB::bind_method(D_METHOD("body_path_from", "handle"), &EnemyBodies::body_path_from);
	ClassDB::bind_method(D_METHOD("body_goal", "handle"), &EnemyBodies::body_goal);
	ClassDB::bind_method(D_METHOD("body_path_requests", "handle"), &EnemyBodies::body_path_requests);
	ClassDB::bind_method(D_METHOD("body_crowd_stats", "handle"), &EnemyBodies::body_crowd_stats);
	ClassDB::bind_method(D_METHOD("body_net_tick", "handle"), &EnemyBodies::body_net_tick);
	ClassDB::bind_method(D_METHOD("body_net_pos", "handle"), &EnemyBodies::body_net_pos);
	ClassDB::bind_method(D_METHOD("body_set_tumbler", "handle", "hit_body", "inertia", "frequency", "damping", "fall_angle", "down_angle", "height", "down_time", "rise_time", "stagger_angle", "knockback"), &EnemyBodies::body_set_tumbler);
	ClassDB::bind_method(D_METHOD("body_push", "handle", "arm", "impulse"), &EnemyBodies::body_push);
	ClassDB::bind_method(D_METHOD("body_knock", "handle"), &EnemyBodies::body_knock);
	ClassDB::bind_method(D_METHOD("body_tumble_base", "handle"), &EnemyBodies::body_tumble_base);
	ClassDB::bind_method(D_METHOD("body_set_rig", "handle", "rig", "arm_l", "arm_r"), &EnemyBodies::body_set_rig);
	ClassDB::bind_method(D_METHOD("body_play", "handle", "clip"), &EnemyBodies::body_play);
	ClassDB::bind_method(D_METHOD("body_acting", "handle"), &EnemyBodies::body_acting);
	ClassDB::bind_method(D_METHOD("body_anim_clip", "handle"), &EnemyBodies::body_anim_clip);
	ClassDB::bind_method(D_METHOD("body_anim_rate", "handle"), &EnemyBodies::body_anim_rate);
	ClassDB::bind_method(D_METHOD("body_set_arm_tumbler", "handle", "side", "inertia", "frequency", "damping", "limit"), &EnemyBodies::body_set_arm_tumbler);
	ClassDB::bind_method(D_METHOD("body_arm_push", "handle", "side", "r", "j"), &EnemyBodies::body_arm_push);
	ClassDB::bind_method(D_METHOD("body_arm_base", "handle", "side"), &EnemyBodies::body_arm_base);
	ClassDB::bind_method(D_METHOD("body_arm_spin", "handle", "side"), &EnemyBodies::body_arm_spin);
	ClassDB::bind_method(D_METHOD("body_arm_tilt", "handle", "side"), &EnemyBodies::body_arm_tilt);
	ClassDB::bind_method(D_METHOD("set_wake_points", "points"), &EnemyBodies::set_wake_points);
	ClassDB::bind_method(D_METHOD("body_wake_state", "handle"), &EnemyBodies::body_wake_state);
	ClassDB::bind_method(D_METHOD("set_priority_points", "points", "velocities", "spaces"), &EnemyBodies::set_priority_points, DEFVAL(PackedVector3Array()), DEFVAL(PackedInt32Array()));
	ClassDB::bind_method(D_METHOD("body_set_backoff", "handle", "radius", "gap", "gain", "speed"), &EnemyBodies::body_set_backoff);
	ClassDB::bind_method(D_METHOD("body_backoff", "handle"), &EnemyBodies::body_backoff);
	ClassDB::bind_method(D_METHOD("body_ghost", "handle"), &EnemyBodies::body_ghost);
	ClassDB::bind_method(D_METHOD("body_tumble_spin", "handle"), &EnemyBodies::body_tumble_spin);
	ClassDB::bind_method(D_METHOD("body_tilt", "handle"), &EnemyBodies::body_tilt);
	ClassDB::bind_method(D_METHOD("body_tumble_state", "handle"), &EnemyBodies::body_tumble_state);
	ClassDB::bind_method(D_METHOD("body_set_ragdoll", "handle", "on", "pelvis"), &EnemyBodies::body_set_ragdoll, DEFVAL(Variant()));
	ClassDB::bind_method(D_METHOD("body_set_knockdown", "handle", "pivot_height", "knock_time"), &EnemyBodies::body_set_knockdown);
	ClassDB::bind_method(D_METHOD("set_players", "positions", "alive", "ids", "sides"), &EnemyBodies::set_players, DEFVAL(PackedByteArray()));
	ClassDB::bind_method(D_METHOD("set_nav_ready", "ready"), &EnemyBodies::set_nav_ready);
	ClassDB::bind_method(D_METHOD("set_tier_override", "tier"), &EnemyBodies::set_tier_override);
	ClassDB::bind_method(D_METHOD("tick", "delta"), &EnemyBodies::tick);
	ClassDB::bind_method(D_METHOD("net_pack"), &EnemyBodies::net_pack);
	ClassDB::bind_method(D_METHOD("get_body_count"), &EnemyBodies::get_body_count);
	ClassDB::bind_method(D_METHOD("get_tier_count", "tier"), &EnemyBodies::get_tier_count);
	ClassDB::bind_method(D_METHOD("get_rest_count"), &EnemyBodies::get_rest_count);
	ClassDB::bind_method(D_METHOD("get_last_tick_usec"), &EnemyBodies::get_last_tick_usec);
	ClassDB::bind_method(D_METHOD("get_traversals"), &EnemyBodies::get_traversals);
	ClassDB::bind_method(D_METHOD("get_land_close"), &EnemyBodies::get_land_close);
	ClassDB::bind_method(D_METHOD("get_closed_links"), &EnemyBodies::get_closed_links);
	ClassDB::bind_method(D_METHOD("get_on_link_count"), &EnemyBodies::get_on_link_count);
	ClassDB::bind_method(D_METHOD("set_flight", "fields"), &EnemyBodies::set_flight);
	ClassDB::bind_method(D_METHOD("get_flight"), &EnemyBodies::get_flight);
	ClassDB::bind_method(D_METHOD("set_gravity_zones", "areas"), &EnemyBodies::set_gravity_zones);
	ClassDB::bind_method(D_METHOD("body_set_flight", "handle", "flight", "speed", "accel_time", "brake_time"), &EnemyBodies::body_set_flight);
	ClassDB::bind_method(D_METHOD("flight_step", "budget_usec"), &EnemyBodies::flight_step);
	ClassDB::bind_method(D_METHOD("zero_g_at", "world"), &EnemyBodies::zero_g_at);
	ClassDB::bind_method(D_METHOD("body_move", "handle"), &EnemyBodies::body_move);
	ClassDB::bind_method(D_METHOD("body_aim", "handle"), &EnemyBodies::body_aim);
	ClassDB::bind_method(D_METHOD("body_pitch", "handle"), &EnemyBodies::body_pitch);
	ClassDB::bind_method(D_METHOD("body_fly_dist", "handle"), &EnemyBodies::body_fly_dist);
	ClassDB::bind_method(D_METHOD("body_detour", "handle"), &EnemyBodies::body_detour);
	ClassDB::bind_method(D_METHOD("body_flight_stats", "handle"), &EnemyBodies::body_flight_stats);
	ClassDB::bind_method(D_METHOD("get_fly_count"), &EnemyBodies::get_fly_count);
	ClassDB::bind_method(D_METHOD("get_last_flight_usec"), &EnemyBodies::get_last_flight_usec);
	ClassDB::bind_method(D_METHOD("body_set_hover", "handle", "height", "climb_speed"), &EnemyBodies::body_set_hover);
	ClassDB::bind_method(D_METHOD("body_set_attack", "handle", "windup_time", "recover_time", "shots", "shot_interval", "range_min", "range_want", "range_max"), &EnemyBodies::body_set_attack);
	ClassDB::bind_method(D_METHOD("body_sees", "handle"), &EnemyBodies::body_sees);
	ClassDB::bind_method(D_METHOD("body_away", "handle"), &EnemyBodies::body_away);
	ClassDB::bind_method(D_METHOD("body_set_muzzles", "handle", "muzzles", "radius"), &EnemyBodies::body_set_muzzles);
	ClassDB::bind_method(D_METHOD("body_lean", "handle"), &EnemyBodies::body_lean);
	ClassDB::bind_method(D_METHOD("body_fly_path", "handle"), &EnemyBodies::body_fly_path);

	BIND_ENUM_CONSTANT(BRAIN_IDLE);
	BIND_ENUM_CONSTANT(BRAIN_CHASE);
	BIND_ENUM_CONSTANT(BRAIN_WINDUP);
	BIND_ENUM_CONSTANT(BRAIN_RECOVER);
	BIND_ENUM_CONSTANT(BRAIN_STAGGER);
	BIND_ENUM_CONSTANT(TIER_NEAR);
	BIND_ENUM_CONSTANT(TIER_FAR);
	BIND_ENUM_CONSTANT(EVENT_ACTION);
	BIND_ENUM_CONSTANT(EVENT_STRIKE);
	BIND_ENUM_CONSTANT(EVENT_PATH);
	BIND_ENUM_CONSTANT(EVENT_ITEMS);
	BIND_ENUM_CONSTANT(EVENT_JUMP);
	BIND_ENUM_CONSTANT(EVENT_LINK_CLOSE);
	BIND_ENUM_CONSTANT(EVENT_LINK_OPEN);
	BIND_ENUM_CONSTANT(EVENT_FALL);
	BIND_ENUM_CONSTANT(EVENT_RISE);
	BIND_ENUM_CONSTANT(EVENT_ROUTE);
	BIND_ENUM_CONSTANT(MOVE_WALK);
	BIND_ENUM_CONSTANT(MOVE_FLY);
	BIND_ENUM_CONSTANT(FLIGHT_ZERO_G);
	BIND_ENUM_CONSTANT(FLIGHT_ALWAYS);
}
