#pragma once

#include "core/math/transform_3d.h"
#include "core/object/object_id.h"
#include "scene/3d/physics/collision_object_3d.h"
#include "servers/physics_3d/physics_server_3d.h"

// Хит-тела врага в подвижном пространстве (кабина турели, лифт) едут с системой её шагом — как физ-тело игрока в ВЕДОМОМ
// (PlayerPhysBody.drive): хит-тела ставит тик врага в позе запросов системы (EnemyTumbler::place — «сразу этому тику»),
// а корпус системы PhysX переносит шагом только после тика; без шага хит-тело на начало следующего тика стоит на шаг
// системы позади корпуса, и запрос, выполнившийся раньше тика врагов (свип снарядов, удар брошенным предметом), видит его
// не там (AGENTS §2.5).
// Два прохода, как у пассажиров систем (FrameCarry: конец тика и начало следующего):
//   * конец тика (отложенный вызов после всех узлов — запросы этого тика видели позу запросов): record(step) — поза
//     хит-тела на первом вызове этого тика и шаг системы; повторный вызов в том же тике (ReferenceFrame.ride: commit
//     системы позже) — тот же шаг заново;
//   * начало следующего тика (physics_frame — после шага PhysX, до узлов и их запросов): apply — поза = шаг × поза
//     конца тика, узлу и серверу.
// Шаг PhysX хит-тело (статика: перенос — телепорт) проходит в позе запросов — там, где его видели корпус системы и тела,
// которые она везёт (FrameCarry: из позы до шага): перенесённое до шага, оно стояло бы на шаг системы впереди них и
// расталкивало пассажиров (труп в едущей кабине отъезжал от хит-форм ходока).
// Спящее хит-тело (EnemyWake: позу тик не ставит) едет так же — остаётся в системе там, где уснуло.
struct EnemyHitRide {
	static constexpr int COUNT = 3; // Торс и две руки

	uint64_t tick = UINT64_MAX; // Физ-тик первого вызова record
	ObjectID ids[COUNT]; // Хит-тела на первом вызове тика
	Transform3D base[COUNT]; // Их поза тогда (мир, поза запросов системы)
	Transform3D step; // Шаг системы этого тика (последний вызов)
	bool pending = false; // Записан, ещё не перенесён (apply)

	void record(const ObjectID *p_ids, uint64_t p_tick, const Transform3D &p_step) {
		if (p_tick != tick) {
			tick = p_tick;
			for (int i = 0; i < COUNT; i++) {
				CollisionObject3D *c = _body(p_ids[i]);
				ids[i] = c != nullptr ? p_ids[i] : ObjectID();
				if (c != nullptr) {
					base[i] = c->get_global_transform();
				}
			}
		}
		step = p_step;
		pending = true;
	}

	void apply() {
		if (!pending) {
			return;
		}
		pending = false;
		for (int i = 0; i < COUNT; i++) {
			CollisionObject3D *c = _body(ids[i]);
			if (c == nullptr) {
				continue;
			}
			const Transform3D pose = step * base[i];
			c->set_global_transform(pose);
			PhysicsServer3D::get_singleton()->body_set_state(c->get_rid(), PhysicsServer3D::BODY_STATE_TRANSFORM, pose);
		}
	}

	static CollisionObject3D *_body(ObjectID p_id) {
		if (!p_id.is_valid()) {
			return nullptr;
		}
		CollisionObject3D *c = Object::cast_to<CollisionObject3D>(ObjectDB::get_instance(p_id));
		return c != nullptr && c->is_inside_tree() ? c : nullptr;
	}
};
