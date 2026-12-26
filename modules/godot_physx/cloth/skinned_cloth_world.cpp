/**************************************************************************/
/*  skinned_cloth_world.cpp                                               */
/**************************************************************************/
/*                         This file is part of:                          */
/*                             GODOT ENGINE                               */
/*                        https://godotengine.org                         */
/**************************************************************************/
/* Copyright (c) 2014-present Godot Engine contributors (see AUTHORS.md). */
/* Copyright (c) 2007-2014 Juan Linietsky, Ariel Manzur.                  */
/*                                                                        */
/* Permission is hereby granted, free of charge, to any person obtaining  */
/* a copy of this software and associated documentation files (the        */
/* "Software"), to deal in the Software without restriction, including    */
/* without limitation the rights to use, copy, modify, merge, publish,    */
/* distribute, sublicense, and/or sell copies of the Software, and to     */
/* permit persons to whom the Software is furnished to do so, subject to  */
/* the following conditions:                                              */
/*                                                                        */
/* The above copyright notice and this permission notice shall be         */
/* included in all copies or substantial portions of the Software.        */
/*                                                                        */
/* THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,        */
/* EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF     */
/* MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. */
/* IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY   */
/* CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT,   */
/* TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE      */
/* SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.                 */
/**************************************************************************/

#include "skinned_cloth_world.h"

#include "../godot_physx_conversions.h"
#include "../godot_physx_server_3d.h"
#include "../objects/godot_physx_area_3d.h"
#include "../objects/godot_physx_body_3d.h"
#include "../shapes/godot_physx_shape_3d.h"
#include "../spaces/godot_physx_space_3d.h"

#include "core/math/face3.h"

#include <PxPhysicsAPI.h>

using namespace physx;

namespace {

// Faces are gathered this much (m) beyond the radius and kept until the cloth has moved as far.
constexpr real_t MARGIN = 0.25;
constexpr PxU32 MAX_MESH_TRIANGLES = 2048; // of one mesh near the cloth, both copies of a two-sided one
constexpr real_t MIN_EDGE = 0.03; // a face with no longer edge than this (m) is lost between the particles

// Every world its own numbers, so a mirrored one can take over the original's.
uint32_t next_revision = 0;

int shape_index_of(const PxShape *p_shape) {
	return (int)reinterpret_cast<uintptr_t>(p_shape->userData);
}

real_t thickness_of(const PxGeometry &p_geometry) {
	if (p_geometry.getType() == PxGeometryType::eBOX) {
		return 2.0 * static_cast<const PxBoxGeometry &>(p_geometry).halfExtents.minElement();
	}
	if (p_geometry.getType() == PxGeometryType::eCONVEXMESH) {
		const PxConvexMeshGeometry &convex = static_cast<const PxConvexMeshGeometry &>(p_geometry);
		return convex.convexMesh->getLocalBounds().getDimensions().multiply(convex.scale.scale.abs()).minElement();
	}
	return 0.0;
}

const void *geometry_of(const PxShape *p_shape) {
	const PxGeometry &geometry = p_shape->getGeometry();
	switch (geometry.getType()) {
		case PxGeometryType::eTRIANGLEMESH:
			return static_cast<const PxTriangleMeshGeometry &>(geometry).triangleMesh;
		case PxGeometryType::eCONVEXMESH:
			return static_cast<const PxConvexMeshGeometry &>(geometry).convexMesh;
		default:
			return p_shape;
	}
}

class WorldFilter : public PxQueryFilterCallback {
public:
	uint32_t mask = 0;
	uint32_t item_mask = 0;
	real_t item_size = 0.0;

	virtual PxQueryHitType::Enum preFilter(const PxFilterData &, const PxShape *p_shape, const PxRigidActor *p_actor, PxHitFlags &) override {
		if (!p_shape || !p_actor || GodotPhysXArea3D::is_area_actor(p_actor)) {
			return PxQueryHitType::eNONE;
		}
		const GodotPhysXBody3D *body = static_cast<const GodotPhysXBody3D *>(p_actor->userData);
		if (!body || (body->get_collision_layer() & mask) == 0) {
			return PxQueryHitType::eNONE;
		}
		const PxGeometry &geometry = p_shape->getGeometry();
		const bool solid = geometry.getType() == PxGeometryType::eBOX || geometry.getType() == PxGeometryType::eCONVEXMESH;
		if (body->get_collision_layer() & item_mask) {
			return solid && thickness_of(geometry) >= item_size ? PxQueryHitType::eBLOCK : PxQueryHitType::eNONE;
		}
		return solid || geometry.getType() == PxGeometryType::eTRIANGLEMESH || geometry.getType() == PxGeometryType::ePLANE ? PxQueryHitType::eBLOCK : PxQueryHitType::eNONE;
	}

	virtual PxQueryHitType::Enum postFilter(const PxFilterData &, const PxQueryHit &, const PxShape *, const PxRigidActor *) override {
		return PxQueryHitType::eBLOCK;
	}
};

} // namespace

void SkinnedClothWorld::_gather_faces(const Query &p_query, const PxShape *p_shape, Body &r_body) {
	r_body.faces.clear();
	const Vector3 center = r_body.gathered_at;
	const real_t reach = p_query.radius + MARGIN;
	auto add = [&](const Vector3 &p_a, const Vector3 &p_b, const Vector3 &p_c) {
		const real_t edge = Math::sqrt(MAX(MAX(p_a.distance_squared_to(p_b), p_b.distance_squared_to(p_c)), p_c.distance_squared_to(p_a)));
		const real_t distance = Face3(p_a, p_b, p_c).get_closest_point_to(center).distance_to(center);
		if (edge < MIN_EDGE || distance > reach) {
			return;
		}
		Face f;
		f.v[0] = p_a;
		f.v[1] = p_b;
		f.v[2] = p_c;
		// The floor before the rivets.
		f.rank = distance - 0.5 * MIN(edge, (real_t)1.0);
		r_body.faces.push_back(f);
	};
	// A parallelogram around p_middle, its front along p_u x p_v.
	auto add_quad = [&](const Vector3 &p_middle, const Vector3 &p_u, const Vector3 &p_v) {
		add(p_middle - p_u - p_v, p_middle + p_u - p_v, p_middle + p_u + p_v);
		add(p_middle - p_u - p_v, p_middle + p_u + p_v, p_middle - p_u + p_v);
	};

	const PxGeometry &geometry = p_shape->getGeometry();
	const PxTransform local = p_shape->getLocalPose();
	switch (geometry.getType()) {
		case PxGeometryType::eTRIANGLEMESH: {
			const PxTriangleMeshGeometry &mesh = static_cast<const PxTriangleMeshGeometry &>(geometry);
			const GodotPhysXBody3D *body = static_cast<const GodotPhysXBody3D *>(p_shape->getActor()->userData);
			const GodotPhysXBody3D::ShapeRef *ref = body->get_shape_ref(r_body.shape_index);
			const GodotPhysXShape3D *shape = ref ? ref->shape : nullptr;
			LocalVector<PxU32> found;
			found.resize(MAX_MESH_TRIANGLES);
			bool overflow = false;
			const PxU32 count = PxMeshQuery::findOverlapTriangleMesh(PxSphereGeometry((PxReal)reach), PxTransform(to_px(center)), mesh, local, found.ptr(), MAX_MESH_TRIANGLES, 0, overflow);
			for (PxU32 i = 0; i < count; i++) {
				bool back = false;
				if (shape) {
					shape->source_face_index(found[i], back);
				}
				if (back) {
					continue; // the flipped copy of a two-sided mesh's triangle
				}
				PxTriangle t;
				PxMeshQuery::getTriangle(mesh, local, found[i], t);
				add(to_godot(t.verts[0]), to_godot(t.verts[1]), to_godot(t.verts[2]));
			}
		} break;

		case PxGeometryType::eBOX: {
			const PxVec3 half = static_cast<const PxBoxGeometry &>(geometry).halfExtents;
			const Transform3D pose = to_godot(local);
			for (int i = 0; i < 3; i++) {
				const int j = (i + 1) % 3;
				const int k = (i + 2) % 3;
				const Vector3 out = pose.basis.get_column(i) * half[i];
				const Vector3 u = pose.basis.get_column(j) * half[j];
				const Vector3 v = pose.basis.get_column(k) * half[k];
				add_quad(pose.origin + out, u, v);
				add_quad(pose.origin - out, v, u);
			}
		} break;

		case PxGeometryType::eCONVEXMESH: {
			const PxConvexMeshGeometry &convex = static_cast<const PxConvexMeshGeometry &>(geometry);
			const PxVec3 *points = convex.convexMesh->getVertices();
			const PxU8 *indices = convex.convexMesh->getIndexBuffer();
			auto corner = [&](PxU32 p_index) { return to_godot(local.transform(convex.scale.transform(points[indices[p_index]]))); };
			const Vector3 middle = to_godot(local.transform(convex.scale.transform(convex.convexMesh->getLocalBounds().getCenter())));
			for (PxU32 p = 0; p < convex.convexMesh->getNbPolygons(); p++) {
				PxHullPolygon polygon;
				if (!convex.convexMesh->getPolygonData(p, polygon)) {
					continue;
				}
				const Vector3 a = corner(polygon.mIndexBase);
				for (PxU32 i = 2; i < polygon.mNbVerts; i++) {
					const Vector3 b = corner(polygon.mIndexBase + i - 1);
					const Vector3 c = corner(polygon.mIndexBase + i);
					// The front is away from the middle, whichever way the scale turned the polygon.
					if ((b - a).cross(c - a).dot(a - middle) >= 0.0) {
						add(a, b, c);
					} else {
						add(a, c, b);
					}
				}
			}
		} break;

		case PxGeometryType::ePLANE: {
			// Its piece around the cloth. PhysX's plane is x = 0, the front along +x.
			const Transform3D pose = to_godot(local);
			const Vector3 n = pose.basis.get_column(0);
			const Vector3 under = center - n * n.dot(center - pose.origin);
			add_quad(under, pose.basis.get_column(1) * (reach * 2.0), pose.basis.get_column(2) * (reach * 2.0));
		} break;

		default:
			break;
	}
}

void SkinnedClothWorld::gather(const Query &p_query) {
	GodotPhysXServer3D *server = GodotPhysXServer3D::get_singleton();
	GodotPhysXSpace3D *space = server ? server->get_space(p_query.space) : nullptr;
	PxScene *scene = space ? space->get_px_scene() : nullptr;
	if (!scene || p_query.mask == 0 || p_query.radius <= 0.0 || !p_query.center.is_finite()) {
		clear();
		return;
	}
	WorldFilter filter;
	filter.mask = p_query.mask;
	filter.item_mask = p_query.item_mask;
	filter.item_size = p_query.item_size;
	const PxQueryFilterData flags(PxQueryFlag::eSTATIC | PxQueryFlag::eDYNAMIC | PxQueryFlag::ePREFILTER | PxQueryFlag::eNO_BLOCK);
	PxOverlapHit touches[SkinnedClothSolverGPU::MAX_WORLD_BODIES];
	PxOverlapBuffer hits(touches, SkinnedClothSolverGPU::MAX_WORLD_BODIES);
	scene->overlap(PxSphereGeometry((PxReal)p_query.radius), PxTransform(to_px(p_query.center)), hits, flags, &filter);

	bool changed = false;
	const Transform3D to_frame = p_query.frame.affine_inverse();
	for (Body &b : bodies) {
		b.seen = false;
	}
	for (PxU32 i = 0; i < hits.getNbTouches(); i++) {
		const PxShape *shape = hits.getTouch(i).shape;
		const PxRigidActor *actor = hits.getTouch(i).actor;
		const RID rid = static_cast<const GodotPhysXBody3D *>(actor->userData)->get_self();
		const int shape_index = shape_index_of(shape);
		const Transform3D pose = to_godot(actor->getGlobalPose());
		Body *body = nullptr;
		for (Body &b : bodies) {
			if (b.rid == rid && b.shape_index == shape_index) {
				body = &b;
				break;
			}
		}
		const bool fresh = body == nullptr;
		if (fresh) {
			Body b;
			b.rid = rid;
			b.shape_index = shape_index;
			bodies.push_back(b);
			body = &bodies[bodies.size() - 1];
			body->world_now = pose;
			body->local_now = to_frame * pose;
			// Until its motion shows: what moves is likely a part of the system.
			body->rides = actor->is<PxRigidStatic>() == nullptr;
		}
		body->seen = true;
		body->world_last = body->world_now;
		body->world_now = pose;
		body->local_last = body->local_now;
		body->local_now = to_frame * pose;
		const Vector3 center = pose.xform_inv(p_query.center);
		if (!fresh) {
			body->rides = body->local_last.xform(center).distance_squared_to(body->local_now.xform(center)) <
					body->world_last.xform(center).distance_squared_to(body->world_now.xform(center));
		}
		body->open = pose.xform_inv(p_query.open);
		const void *geometry = geometry_of(shape);
		if (fresh || body->geometry != geometry || body->gathered_at.distance_squared_to(center) > MARGIN * MARGIN) {
			const GodotPhysXBody3D::ShapeRef *ref = static_cast<const GodotPhysXBody3D *>(actor->userData)->get_shape_ref(shape_index);
			body->geometry = geometry;
			body->two_sided = ref && ref->shape && ref->shape->has_backface_collision();
			body->gathered_at = center;
			_gather_faces(p_query, shape, *body);
			changed = true;
		}
	}
	for (uint32_t i = 0; i < bodies.size();) {
		if (bodies[i].seen) {
			i++;
		} else {
			bodies.remove_at(i);
			changed = true;
		}
	}
	if (changed) {
		_pack_faces();
	}
}

void SkinnedClothWorld::_pack_faces() {
	constexpr uint32_t MAX_FACES = SkinnedClothSolverGPU::MAX_WORLD_FACES;
	uint32_t total = 0;
	for (const Body &b : bodies) {
		total += b.faces.size();
	}
	real_t cut = 0.0;
	if (total > MAX_FACES) {
		LocalVector<real_t> ranks;
		ranks.reserve(total);
		for (const Body &b : bodies) {
			for (const Face &f : b.faces) {
				ranks.push_back(f.rank);
			}
		}
		ranks.sort();
		cut = ranks[MAX_FACES - 1];
	}
	packed.resize(MIN(total, MAX_FACES) * 12);
	packed_counts.resize(bodies.size());
	float *w = packed.ptrw();
	uint32_t n = 0;
	for (uint32_t i = 0; i < bodies.size(); i++) {
		int count = 0;
		for (const Face &f : bodies[i].faces) {
			if (n == MAX_FACES || (total > MAX_FACES && f.rank > cut)) {
				continue;
			}
			for (const Vector3 &v : f.v) {
				w[0] = v.x;
				w[1] = v.y;
				w[2] = v.z;
				w[3] = 0.0f;
				w += 4;
			}
			n++;
			count++;
		}
		packed_counts[i] = count;
	}
	revision = ++next_revision;
}

const SkinnedClothWorld::Placed *SkinnedClothWorld::_find_before(const RID &p_rid, int p_shape_index) const {
	for (const Placed &p : placed_before) {
		if (p.rid == p_rid && p.shape_index == p_shape_index) {
			return &p;
		}
	}
	return nullptr;
}

void SkinnedClothWorld::place(real_t p_fraction, const Transform3D &p_frame) {
	SWAP(placed, placed_before);
	placed.clear();
	int first = 0;
	for (uint32_t i = 0; i < bodies.size(); i++) {
		const Body &b = bodies[i];
		const Transform3D &last = b.rides ? b.local_last : b.world_last;
		const Transform3D &now = b.rides ? b.local_now : b.world_now;
		const Transform3D at = last == now ? now : last.interpolate_with(now, p_fraction);
		Placed p;
		p.rid = b.rid;
		p.shape_index = b.shape_index;
		p.now = b.rides ? p_frame * at : at;
		p.two_sided = b.two_sided;
		p.open = b.open;
		p.first = first;
		p.count = packed_counts[i];
		first += p.count;
		if (const Placed *before = _find_before(p.rid, p.shape_index)) {
			p.last = before->last;
			p.stepped = before->stepped;
		}
		placed.push_back(p);
	}
}

void SkinnedClothWorld::mirror(const SkinnedClothWorld &p_of, const Transform3D &p_mirror) {
	SWAP(placed, placed_before);
	placed.clear();
	for (const Placed &of : p_of.placed) {
		Placed p = of;
		// (A mirrored body's own space is mirrored with it: its faces and their fronts are as they were.)
		p.now = p_mirror * of.now;
		p.stepped = false;
		if (const Placed *before = _find_before(p.rid, p.shape_index)) {
			p.last = before->last;
			p.stepped = before->stepped;
		}
		placed.push_back(p);
	}
	packed = p_of.packed;
	revision = p_of.revision;
}

void SkinnedClothWorld::clear() {
	bodies.clear();
	placed.clear();
	placed_before.clear();
	packed.clear();
	packed_counts.clear();
}

void SkinnedClothWorld::forget_motion() {
	for (Placed &p : placed) {
		p.stepped = false;
	}
}

SkinnedClothSolver::World SkinnedClothWorld::pack(const Transform3D &p_carry) {
	SkinnedClothSolver::World out;
	out.faces = packed;
	out.revision = revision;
	out.bodies.resize(placed.size() * 32);
	float *w = out.bodies.ptrw();
	for (Placed &p : placed) {
		const Transform3D last = p.stepped ? p_carry * p.last : p.now;
		const Transform3D *poses[2] = { &last, &p.now };
		for (const Transform3D *pose : poses) {
			for (int j = 0; j < 4; j++) {
				const Vector3 v = j == 0 ? pose->origin : pose->basis.get_column(j - 1);
				w[j * 4 + 0] = v.x;
				w[j * 4 + 1] = v.y;
				w[j * 4 + 2] = v.z;
				w[j * 4 + 3] = 0.0f;
			}
			w += 16;
		}
		// What the shader's World buffer has in the w's.
		float *body = w - 32;
		body[0 * 4 + 3] = (float)p.first;
		body[4 * 4 + 3] = (float)p.count;
		body[1 * 4 + 3] = p.open.x;
		body[2 * 4 + 3] = p.open.y;
		body[3 * 4 + 3] = p.open.z;
		body[5 * 4 + 3] = p.two_sided ? 1.0f : 0.0f;
		p.last = p.now;
		p.stepped = true;
	}
	return out;
}

PackedVector3Array SkinnedClothWorld::get_faces() const {
	PackedVector3Array out;
	const float *f = packed.ptr();
	for (const Placed &p : placed) {
		for (int i = p.first * 3; i < (p.first + p.count) * 3; i++) {
			out.push_back(p.now.xform(Vector3(f[i * 4], f[i * 4 + 1], f[i * 4 + 2])));
		}
	}
	return out;
}
