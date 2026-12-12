#pragma once

#include "core/math/math_defs.h"
#include "core/object/ref_counted.h"
#include "core/templates/hash_map.h"
#include "core/templates/local_vector.h"
#include "core/variant/typed_array.h"
#include "scene/resources/3d/world_3d.h"
#include "servers/physics_3d/physics_server_3d.h"

class Node3D;

// Рой снарядов карты (spec docs/superpowers/specs/2026-11-02-projectile-swarm-cpp-design.md §3): состояние всех
// снарядов и свип всех за физ-тик одним проходом (AGENTS §2.9). Перенос прежнего ProjectileWorld (GDScript) один в
// один: закон полёта p(a) = p0 + v0·a + ½·g·a² (g — вниз); возраст «настоящего» своего — по тикам от born_tick,
// чужого — по часам (net_now − t0_local); свип сферы radius от swept_age до min(age, life) (cast_motion), первое
// касание — остановка; нормаль — rest_info сферы, сдвинутой за касание по ходу на contact_steps (пусто — против хода),
// точка — центр минус нормаль·radius; не попал и age ≥ life — остановка в life. Остановленный хранится keep_s; сверх
// max_live вытесняется старейший. Снаряд — по ключу роя (выдаёт add; номер выстрела рою не нужен). События
// (остановки, удаления) забирает ProjectileWorld; разбор касания в Hit — у него. Поля кадра (shown, flashed) пишет и
// читает только ProjectileViews (AGENTS §2.2).
// Пространство снаряда (AGENTS §3.5, правило пространства тел): 0 — мир (корабль, снаружи); подвижная система (кабина
// турели, лифт — space_add) — p0, v0, тяжесть (вниз — к полу системы, −Y её осей) и закон полёта в её осях; свип тика —
// отрезок закона, переведённый в мир позой запросов системы этого тика (query_xform: её видят тела PhysX до шага), то есть
// путь относительно системы — снаряд едет с ней, ход системы ему скорости не даёт. Точки касания, интереса сна и
// показанная — мир; точка касания ещё и в осях пространства касания (вспышка едет с ним). Пространство выбирает стрелок
// при вылете (ProjectileWorld: по системе стрелка); после вылета не меняется.
// Твёрдые тела подвижных систем (корпус кабины турели, кабина лифта — space_add) — один закон для всех снарядов
// (projectile_swarm_frames.cpp): свип в своём пространстве их не видит (кроме тел своей системы — с ними снаряд едет);
// против тел каждой чужой системы — свой свип относительно неё: от точки прошлого шага роя, перенесённой шагом системы
// между двумя последними позами запросов (Q_k · Q_{k−1}⁻¹ · p(k−1)), до точки этого тика — две настоящие позы соседних
// тиков, без прогноза. Ближайшее по времени касание из всех свипов — остановка. У стоящей системы относительный отрезок
// равен абсолютному. Снаряд мира против корпуса, уходящего навстречу на 2 м за тик, — касание на его обшивке.
// Тела, которые едут с системой, не будучи её телами (пассажиры, хит-тела врагов), — в свипе своего пространства.
class ProjectileSwarm : public RefCounted {
	GDCLASS(ProjectileSwarm, RefCounted);
	friend class ProjectileViews;

	static constexpr int FRAME_TRIES = 4; // Свип относительно системы: предел обходов чужих тел на отрезке

	struct Shot {
		int64_t key = 0;
		int space = 0; // Пространство (spaces; 0 — мир): p0, v0 и закон полёта — в его осях
		bool auth = true;
		int64_t born_tick = 0; // Свой: физ-тик рождения
		double t0_local = 0.0; // Чужой: момент вылета на нашей шкале «настоящего» стрелка, с
		Vector3 p0;
		Vector3 v0;
		double gravity = 0.0;
		real_t radius = 0.1;
		double life = 1.0;
		double wake_extra = 0.0; // Радиус сплеша рецепта для точки интереса, м
		int view_type = 0; // Номер типа показа (ProjectileViews)
		PhysicsDirectSpaceState3D::ShapeParameters q; // Свип своего пространства: форма; exclude — стрелка и тела систем
		LocalVector<RID> own_ex; // Исключения стрелка (add)
		uint32_t ex_ver = 0; // Версия тел систем в q.exclude (solids_ver)
		double swept_age = 0.0;
		double stop_age = Math::INF;
		bool has_impact = false;
		Vector3 hit_point; // Мир (поза запросов в тике касания)
		Vector3 hit_normal;
		int hit_space = 0; // Пространство касания: своё или чужой системы, чьё тело задето
		Vector3 hit_local; // Точка касания в осях пространства касания
		Dictionary info; // Касание своего: словарь как get_rest_info; иначе пусто
		// Поля кадра (ProjectileViews)
		Vector3 shown; // Последняя показанная точка (задержка показа чужого)
		bool flashed = false;

		bool stopped() const { return stop_age < Math::INF; }
		Vector3 pos_at(double p_age) const {
			return p0 + v0 * (real_t)p_age + Vector3(0, -1, 0) * (real_t)(0.5 * gravity * p_age * p_age);
		}
		Vector3 vel_at(double p_age) const {
			return v0 + Vector3(0, -1, 0) * (real_t)(gravity * p_age);
		}
	};

	struct Space {
		ObjectID node_id; // Подвижная система (ReferenceFrame: query_xform / render_xform); у мира — нет
		Transform3D xf; // Поза запросов на последнем шаге роя (мир ← оси пространства)
		Transform3D prev; // Поза запросов на шаге роя до него (у мира и на первом шаге системы — xf)
		Transform3D moved; // Шаг системы между ними: xf · prev⁻¹ (мир → мир)
		bool stepped = false; // Шаг роя с системой уже был (prev — её поза)
		bool alive = true; // Узел системы жив на последнем шаге
		LocalVector<RID> solids; // Твёрдые тела системы (статика и кинематика под её узлом)
		Vector3 bound_c; // Сфера охвата твёрдых тел в осях системы: центр
		real_t bound_r = -1.0; // Радиус; < 0 — без отсева
	};

	// Касание тела чужой системы (projectile_swarm_frames.cpp)
	struct FrameHit {
		int space = 0;
		real_t u = 1.0; // Доля отрезка тика
		Vector3 at; // Центр снаряда в касании (мир, поза запросов системы)
		PhysicsDirectSpaceState3D::ShapeRestInfo info;
	};

	LocalVector<Shot> shots; // Порядок добавления
	LocalVector<Space> spaces; // [0] — мир
	HashMap<real_t, RID> spheres; // Форма сферы по радиусу
	uint32_t mask = 1 | 4 | 8 | 16 | 128;
	LocalVector<real_t> contact_steps;
	int max_live = 512;
	double keep_s = 1.0;
	int64_t next_key = 1;
	uint32_t solids_ver = 1; // Растёт с каждой системой (space_add)
	PackedInt64Array stopped_ev;
	PackedInt64Array removed_ev;

	RID _sphere(real_t p_radius);
	void _step_spaces();
	Transform3D _query(int p_space) const;
	int _find(int64_t p_key) const;
	void _advance(PhysicsDirectSpaceState3D *p_space, Shot &p_s, double p_age);
	bool _contact(PhysicsDirectSpaceState3D *p_space, PhysicsDirectSpaceState3D::ShapeParameters &p_q, const Vector3 &p_at,
			const Vector3 &p_dir, PhysicsDirectSpaceState3D::ShapeRestInfo &r_info);
	// projectile_swarm_frames.cpp
	void _exclude_solids(HashSet<RID> &r_ex, int p_keep) const;
	void _shot_exclude(Shot &p_s) const;
	bool _sweep_frames(PhysicsDirectSpaceState3D *p_space, const Shot &p_s, const Vector3 &p_prev, const Vector3 &p_to,
			real_t p_limit, FrameHit &r_hit);

protected:
	static void _bind_methods();

public:
	void setup(int p_mask, const PackedFloat64Array &p_contact_steps, int p_max_live, double p_keep_s);
	int64_t add(bool p_auth, int64_t p_born_tick, double p_t0_local, const Vector3 &p_p0, const Vector3 &p_v0,
			double p_gravity, real_t p_radius, double p_life, const TypedArray<RID> &p_exclude, double p_wake_extra,
			int p_view_type, int p_space = 0);
	// Подвижная система p_frame (ReferenceFrame) — пространство снарядов; номер (≥ 1). p_solids — её твёрдые тела,
	// p_bound — сфера их охвата в осях системы (x, y, z — центр, w — радиус; w < 0 — без отсева). Число пространств (с
	// миром) — get_space_count
	int space_add(Node3D *p_frame, const TypedArray<RID> &p_solids = TypedArray<RID>(),
			const Vector4 &p_bound = Vector4(0, 0, 0, -1));
	int get_space_count() const { return (int)spaces.size(); }
	void stop(int64_t p_key, double p_age, const Vector3 &p_point, const Vector3 &p_normal);
	void step(const Ref<World3D> &p_world, int64_t p_tick, int p_tps, double p_net_now);
	PackedInt64Array events_stopped();
	PackedInt64Array events_removed();
	Dictionary state(int64_t p_key) const;
	PackedVector4Array append_wake(const PackedVector4Array &p_points, double p_lead, double p_shot_r);
	int count() const { return (int)shots.size(); }

	ProjectileSwarm();
	~ProjectileSwarm();
};
