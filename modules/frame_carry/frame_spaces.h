#pragma once

#include "core/math/aabb.h"
#include "core/math/transform_3d.h"
#include "core/object/object_id.h"
#include "core/templates/hash_map.h"
#include "core/templates/local_vector.h"
#include "core/variant/array.h"

class Node3D;

// Геометрия подвижных систем и их зон этого тика для FrameCarry: системы (ReferenceFrame.spaces) — поза запросов, шаг,
// центр масс главного тела, правило пространства (space_by_state: по состоянию тела — кабина турели; иначе по объёму —
// лифт); зоны (ReferenceFrame.zones, GravityZone) — коробки, поза, тяжесть, сопротивление, сфера опроса. sync — снимок
// систем и зон на pre (вызов GDScript на систему и зону); refresh_accel — тяжесть зон системы в позе её commit; zone_at —
// зона точки (мир, поза запросов; все системы или только одного правила); frame_zone — зона системы у точки; distance_out
// — точка от объёма системы (страховка); is_close — точка у какой-нибудь зоны (дальше за тик в зону не попасть). Коробки
// зон и центры масс главных тел — раз на зону и систему (кэш до конца мира).
struct FrameSpaces {
	// Опрос: тело дальше этого от сферы коробок зон систем (поза commit) за тик в зону не попадёт (шаг системы до ~2 м +
	// своя скорость до ~500 м/с) — принадлежность не проверяется и «свободным у системы» оно не числится; пассажир —
	// выходит. Тела на корабле вдали от систем стоят опросу поиска в списке, а не проверки зон.
	static constexpr real_t NEAR_MARGIN = 8.0;

	// Коробки зоны (как GravityZone._ready): без поворота — в кадре зоны, с поворотом — в своём кадре (inv).
	struct ZoneShape {
		int priority = 0;
		LocalVector<AABB> boxes;
		LocalVector<Transform3D> inv;
		LocalVector<uint8_t> rot;
		AABB bounds;
	};
	// Система этого тика (pre).
	struct FrameTick {
		ObjectID id;
		Transform3D query; // Поза запросов этого тика
		Transform3D step; // Шаг на pre (commit этого тика уже был — его шаг; не было — единичный)
		Vector3 field; // Центр масс главного тела в кадре системы
		bool by_state = false; // Пространство тел — по состоянию (ReferenceFrame.space_by_state), иначе по объёму зон
	};
	// Зона системы этого тика (порядок — системы по порядку, зоны — по ReferenceFrame.zones).
	struct ZoneTick {
		ObjectID id;
		int frame = -1; // Индекс в frames
		const ZoneShape *shape = nullptr;
		Transform3D to_local; // Мир → кадр зоны (поза на pre)
		Vector3 accel; // GravityZone.accel (на pre; на шаге системы — снова)
		real_t damp = 0.0; // Сопротивление зоны (Area3D.linear_damp на pre), 1/с
		Vector3 near_c; // Сфера коробок зоны (мир, поза на pre) — опрос
		real_t near_r2 = 0.0; // (радиус + NEAR_MARGIN)²
	};

	LocalVector<FrameTick> frames;
	LocalVector<ZoneTick> zones;

	void sync(const Array &p_frames);
	void clear();
	void refresh_accel(int p_frame);
	int frame(ObjectID p_id) const;
	int zone_at(const Vector3 &p_point, int p_by_state = -1) const;
	int frame_zone(int p_frame, const Vector3 &p_point) const;
	real_t distance_out(int p_frame, const Vector3 &p_point) const;
	bool is_close(const Vector3 &p_point) const;

private:
	HashMap<ObjectID, ZoneShape> shapes; // Коробки зон (раз на зону)
	HashMap<ObjectID, Vector3> fields; // Центр масс главного тела системы в её кадре (раз на систему)

	const ZoneShape *_shape(Node3D *p_zone);
	Vector3 _field(Node3D *p_frame);
	static bool _contains(const ZoneTick &p_z, const Vector3 &p_point);
};
