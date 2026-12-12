#pragma once

#include "frame_spaces.h"

#include "core/math/transform_3d.h"
#include "core/object/ref_counted.h"
#include "core/templates/hash_map.h"
#include "core/templates/local_vector.h"
#include "core/variant/array.h"
#include "core/variant/callable.h"

class Node;
class RigidBody3D;

// Пассажиры подвижных систем отсчёта карты — горячий путь мира FrameRiders (GDScript проекта; закон езды, ловушки и
// решения — шапка _game/core/frame/frame_riders.gd; AGENTS §2.9, §3.5): перенос один в один, плоские записи, один
// проход в конце физ-тика (pre: пространство тела, тяжесть и сопротивление к полу системы, несение шагом системы —
// ReferenceFrame.ride раз на систему, не на тело) и один в начале следующего (post: поправка позы, вычет несения). Тела —
// предметы карты (группа дерева, setup) и группы (add_group: тела куклы, первое — якорь: пространство группы по нему, в
// каком бы режиме он ни был; кинематические тела группы не едут — их ведут писатели, — но их пространство — пространство
// группы). Пространство тела или группы — по правилу системы: система по состоянию (space_by_state: кабина турели) —
// память тела (Owner): первая встреча — по точке, дальше её меняют только события (set_space / set_group_space) и
// страховка (глубже deep_margin вне объёма своей системы дольше deep_time — корабль); память переживает кинематику
// (держимое, кобура). Пассажир такой системы получает тяжесть и сопротивление её зоны от мира (Area зоны тела не трогает
// — GravityZone). Вне систем по состоянию — системы по объёму (лифт): пространство по зонам геометрией каждый тик, как
// раньше. Работа с телом — PhysicsServer3D и узел (C++), без вызовов GDScript на тело; на систему и зону за тик —
// query_xform / step_xform / zones / ride / accel / space_by_state (GDScript; геометрия систем и зон тика —
// FrameSpaces). Поза тела в несении — узла: тело, перенесённое записью узла в этом тике (кукла из запаса), сервер получит
// только на сбросе преобразований дерева после отложенных вызовов.
class FrameCarry : public RefCounted {
	GDCLASS(FrameCarry, RefCounted);

public:
	static constexpr double EPS_MIN = 1.0e-6; // Поправка позы меньше — не писать, м
	static constexpr double DAMP_FLOOR = 1.0e-3; // Нижний предел 1 − k·dt (затухание больше тика)

private:
	struct Rider {
		ObjectID body;
		RID rid;
		ObjectID frame;
		ObjectID zone;
		int zi = -1; // Индекс зоны в spaces.zones этого тика
		Vector3 com_l; // Центр масс в кадре тела
		uint64_t tick = 0; // Физ-тик последнего pre
		bool entering = true; // Первый тик в пространстве: скорость в мире не трогать
		Vector3 v; // Своя скорость на pre (относительно системы, мировые оси позы запросов)
		Vector3 w;
		Vector3 u; // Скорость несения центра масс, отданная шагу
		Vector3 uw;
		Vector3 eps; // Поправка позы после шага
		bool carried = false; // Шаг этого тика с несением (post вычтет)
		bool written = false; // Скорость тела переписана на этом тике
		bool damped = false; // Сопротивление тела на сервере — зоны системы по состоянию (снять — по узлу)
	};
	// Память пространства тела или группы (системы по состоянию).
	struct Owner {
		ObjectID frame; // Система по состоянию; пусто — корабль (и системы по объёму — геометрией)
		double deep = 0.0; // Страховка: столько, с, подряд глубже deep_margin вне объёма своей системы
		uint64_t tick = 0; // Физ-тик последнего pre, где тело видели (учёт записей)
		bool set = false; // Задана (первая встреча — по точке)
	};
	struct Group {
		LocalVector<ObjectID> bodies; // Первое — якорь пространства
		ObjectID frame; // Пространство группы по последнему pre (или set_group_space)
		ObjectID zone;
		Owner own;
	};

	StringName group_name; // Группа дерева предметов карты (setup)
	LocalVector<Rider> riders;
	HashMap<ObjectID, uint32_t> rider_at;
	HashMap<ObjectID, uint64_t> free_seen; // Свободные динамические тела корабля → физ-тик pre, где их видели
	HashMap<ObjectID, Owner> owned; // Предметы карты → память пространства
	double deep_time = 1.0; // Страховка (числа игрока — PlayerZone.DEEP_TIME / DEEP_MARGIN; set_insurance), с
	double deep_margin = 3.0; // …, м
	HashMap<int64_t, Group> groups;
	HashMap<ObjectID, int64_t> member_of; // Тело группы → группа
	HashMap<ObjectID, Callable> step_cbs; // Шаг системы → _on_step (раз на систему)
	FrameSpaces spaces; // Системы и зоны этого тика (pre)
	LocalVector<uint8_t> ridden; // По системам spaces.frames: есть пассажиры этого тика (ride)
	uint64_t pre_tick = UINT64_MAX;
	int seen = 0; // Тел и групп опрошено на последнем pre (цена)

	static RigidBody3D *_body(ObjectID p_id);
	static bool _dynamic(const RigidBody3D *p_rb);
	int _rider(ObjectID p_id) const;
	void _erase(uint32_t p_i);
	void _place(RigidBody3D *p_rb, int p_zi, uint64_t p_t);
	void _gravity(const Rider &p_r, RigidBody3D *p_rb, const Vector3 &p_accel);
	void _damp(Rider &r_r, RigidBody3D *p_rb, int p_zi);
	void _restore(const Rider &p_r);
	void _own_at(Owner &r_o, const Vector3 &p_at, bool p_close) const;
	int _owned_zone(Owner &r_o, const Vector3 &p_at, bool p_insure, double p_dt, const Node *p_who);
	int _state_frame(const Owner *p_o) const;
	void _carry(Rider &r_r, const Transform3D &p_step, const FrameSpaces::FrameTick &p_f);
	void _write(const Rider &p_r, const Vector3 &p_v, const Vector3 &p_w);
	void _on_step(const Transform3D &p_step, int64_t p_frame);

protected:
	static void _bind_methods();

public:
	void setup(const StringName &p_group);
	void pre(const Array &p_frames);
	void post();
	void add_group(int64_t p_id, const Array &p_bodies);
	void remove_group(int64_t p_id);
	void set_space(Object *p_body, Object *p_frame);
	void set_group_space(int64_t p_id, Object *p_frame);
	void set_insurance(double p_time, double p_margin);
	Object *space_state(Object *p_body) const;
	Object *frame_of(Object *p_body) const;
	Object *zone_of(Object *p_body) const;
	int count() const { return (int)riders.size(); }
	int get_seen() const { return seen; }
};
