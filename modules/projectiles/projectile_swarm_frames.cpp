#include "projectile_swarm.h"

#include "core/math/geometry_3d.h"

// Твёрдые тела подвижных систем в свипе роя (заголовок ProjectileSwarm): свип своего пространства их не видит (кроме
// тел своей системы), против тел каждой чужой системы — свой свип относительно неё. Отбора «только тела системы» в
// запросах физики нет (фильтр — exclude и маска): свип относительно системы видит всё, кроме тел других систем и
// исключений стрелка, и чужое тело на пути обходит исключением и повтором (до FRAME_TRIES).

// Тела всех систем, кроме p_keep (0 — всех), — в исключения r_ex.
void ProjectileSwarm::_exclude_solids(HashSet<RID> &r_ex, int p_keep) const {
	for (uint32_t i = 1; i < spaces.size(); i++) {
		if ((int)i == p_keep) {
			continue;
		}
		for (const RID &rid : spaces[i].solids) {
			r_ex.insert(rid);
		}
	}
}

// Исключения свипа своего пространства: стрелка и тела чужих систем (тела своей — видит, с ними снаряд едет).
void ProjectileSwarm::_shot_exclude(Shot &p_s) const {
	p_s.q.exclude.clear();
	for (const RID &rid : p_s.own_ex) {
		p_s.q.exclude.insert(rid);
	}
	_exclude_solids(p_s.q.exclude, p_s.space);
	p_s.ex_ver = solids_ver;
}

// Касание тел чужих систем раньше доли p_limit отрезка тика: на каждую систему — отрезок от точки прошлого шага p_prev
// (мир), перенесённой шагом системы между её позами запросов прошлого и этого шага, до точки этого тика p_to; отсев —
// сфера охвата тел системы. Ближайшее по времени — в r_hit (нормаль — rest_info по телу системы, иначе нормаль свипа).
bool ProjectileSwarm::_sweep_frames(PhysicsDirectSpaceState3D *p_space, const Shot &p_s, const Vector3 &p_prev,
		const Vector3 &p_to, real_t p_limit, FrameHit &r_hit) {
	bool found = false;
	for (uint32_t j = 1; j < spaces.size(); j++) {
		const Space &sp = spaces[j];
		if ((int)j == p_s.space || !sp.alive || sp.solids.is_empty() || p_limit <= (real_t)0.0) {
			continue;
		}
		const Vector3 from = sp.moved.xform(p_prev);
		if (sp.bound_r >= (real_t)0.0) {
			const Vector3 c = sp.xf.xform(sp.bound_c);
			if (c.distance_to(Geometry3D::get_closest_point_to_segment(c, from, p_to)) > sp.bound_r + p_s.radius) {
				continue;
			}
		}
		const Vector3 motion = p_to - from;
		PhysicsDirectSpaceState3D::ShapeParameters q;
		q.shape_rid = p_s.q.shape_rid;
		q.collision_mask = p_s.q.collision_mask;
		for (const RID &rid : p_s.own_ex) {
			q.exclude.insert(rid);
		}
		_exclude_solids(q.exclude, (int)j);
		for (int t = 0; t < FRAME_TRIES; t++) {
			q.transform = Transform3D(Basis(), from);
			q.motion = motion * p_limit;
			real_t safe = 1.0;
			real_t unsafe = 1.0;
			PhysicsDirectSpaceState3D::ShapeRestInfo info;
			if (!p_space->cast_motion(q, safe, unsafe, &info) || unsafe >= (real_t)1.0 || !info.rid.is_valid()) {
				break;
			}
			if (!sp.solids.has(info.rid)) {
				q.exclude.insert(info.rid); // Чужое тело на отрезке — мимо него
				continue;
			}
			const real_t u = unsafe * p_limit;
			r_hit.space = (int)j;
			r_hit.u = u;
			r_hit.at = from + motion * u;
			r_hit.info = info;
			PhysicsDirectSpaceState3D::ShapeRestInfo ri;
			if (_contact(p_space, q, r_hit.at, motion.normalized(), ri) && ri.rid == info.rid) {
				r_hit.info = ri;
			}
			p_limit = u;
			found = true;
			break;
		}
	}
	return found;
}
