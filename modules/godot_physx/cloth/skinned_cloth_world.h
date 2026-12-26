/**************************************************************************/
/*  skinned_cloth_world.h                                                 */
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

#pragma once

#include "skinned_cloth_solver.h"

#include "core/math/transform_3d.h"
#include "core/templates/local_vector.h"
#include "core/templates/rid.h"
#include "core/variant/variant.h"

namespace physx {
class PxShape;
} //namespace physx

// What a skinned cloth rests on besides its character: the floor, walls and
// crates around it, as triangles. A trimesh gives its triangles near the
// cloth, a box, a convex hull and a world boundary their own faces. Every body
// keeps its faces in its own space, so while the cloth stays about where it is
// only the bodies' poses change from frame to frame.
//
// Gathered once per physics tick, in the poses the physics queries see, and
// drawn between the last two of them; a body that moves with the character's
// moving system (a lift, a cabin) is kept in that system's axes instead, and
// so is placed exactly where the system is drawn.
class SkinnedClothWorld {
public:
	struct Query {
		RID space;
		Vector3 center; // what's within radius of it
		real_t radius = 0.0;
		Vector3 open; // a point in the open: two-sided faces turn their front to it
		uint32_t mask = 0;
		// Bodies on these layers count only with boxes and hulls at least item_size thick (thinner ones would slip
		// between the particles).
		uint32_t item_mask = 0;
		real_t item_size = 0.0;
		Transform3D frame; // the moving system, as the physics queries see it this tick
	};

	void gather(const Query &p_query);
	void place(real_t p_fraction, const Transform3D &p_frame);
	void mirror(const SkinnedClothWorld &p_of, const Transform3D &p_mirror);
	void clear();
	// The cloth starts over: where the bodies were last step doesn't matter.
	void forget_motion();

	// For the solver, as placed now, after where the last call had it (moved by p_carry since).
	SkinnedClothSolver::World pack(const Transform3D &p_carry);
	// The faces as placed now (world space, 3 corners each), for debugging.
	PackedVector3Array get_faces() const;

private:
	struct Face {
		Vector3 v[3]; // body space, counter-clockwise from the front
		real_t rank = 0.0; // the lower, the sooner it's taken when there are too many
	};
	struct Body {
		RID rid;
		int shape_index = 0;
		const void *geometry = nullptr; // the shape or its mesh: another one means other faces
		bool two_sided = false;
		bool seen = false;
		// Poses at the last two ticks, in the world and in the moving system.
		Transform3D world_last, world_now;
		Transform3D local_last, local_now;
		bool rides = false; // moves with the system
		Vector3 open; // Query::open in the body's space
		Vector3 gathered_at; // Query::center likewise when the faces were gathered
		LocalVector<Face> faces;
	};
	// A body as it's drawn.
	struct Placed {
		RID rid;
		int shape_index = 0;
		Transform3D now;
		Transform3D last; // at the last step
		bool stepped = false; // there was one
		bool two_sided = false;
		Vector3 open;
		int first = 0; // in `packed`
		int count = 0;
	};

	LocalVector<Body> bodies;
	LocalVector<Placed> placed; // in the order of `bodies` as last placed
	LocalVector<Placed> placed_before;
	PackedFloat32Array packed; // 12 floats per face, as the solver takes them
	LocalVector<int> packed_counts; // per body
	uint32_t revision = 0;

	static void _gather_faces(const Query &p_query, const physx::PxShape *p_shape, Body &r_body);
	void _pack_faces();
	const Placed *_find_before(const RID &p_rid, int p_shape_index) const;
};
