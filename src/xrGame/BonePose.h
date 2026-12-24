#pragma once

#include "../Include/xrRender/Kinematics.h"
#include "../xrEngine/bone.h"

// Small helpers for procedural posing of already calculated skeletons
namespace BonePose
{
	// shortest arc rotation from direction a to direction b, applied to the vector v
	inline void RotateArc(Fvector& v, const Fvector& a, const Fvector& b)
	{
		Fvector n;
		n.crossproduct(a, b);
		if (n.magnitude() < 0.0001f)
			return;
		n.normalize();

		Fvector side_a, side_b;
		side_a.crossproduct(n, a);
		side_b.crossproduct(n, b);

		const float along	= v.dotproduct(a);
		const float side	= v.dotproduct(side_a);
		const float axis	= v.dotproduct(n);

		v.mul(b, along);
		v.mad(side_b, side);
		v.mad(n, axis);
	}

	inline void RotateSubtree(IKinematics& K, u16 bone, const Fvector& pivot, const Fvector& from, const Fvector& to)
	{
		CBoneData&		data		= K.LL_GetData(bone);
		CBoneInstance&	instance	= K.LL_GetBoneInstance(bone);
		Fmatrix&		M			= instance.mTransform;

		RotateArc(M.i, from, to);
		RotateArc(M.j, from, to);
		RotateArc(M.k, from, to);

		Fvector offset;
		offset.sub(M.c, pivot);
		RotateArc(offset, from, to);
		M.c.add(pivot, offset);

		instance.mRenderTransform.mul_43(M, data.m2b_transform);

		for (CBoneData* child : data.children)
		{
			if (K.LL_GetBoneVisible(child->GetSelfID()))
				RotateSubtree(K, child->GetSelfID(), pivot, from, to);
		}
	}

	// turns the bone so that its child lies in the wanted direction
	inline void AimBone(IKinematics& K, u16 bone, u16 child, const Fvector& wanted, float weight)
	{
		const Fvector pivot = K.LL_GetBoneInstance(bone).mTransform.c;

		Fvector from;
		from.sub(K.LL_GetBoneInstance(child).mTransform.c, pivot);
		if (from.magnitude() < 0.001f)
			return;
		from.normalize();

		Fvector to;
		to.lerp(from, wanted, weight);
		if (to.magnitude() < 0.001f)
			return;
		to.normalize();

		RotateSubtree(K, bone, pivot, from, to);
	}

	inline bool IsInSubtree(IKinematics& K, u16 bone, u16 root)
	{
		while (bone != BI_NONE)
		{
			if (bone == root)
				return true;
			bone = K.LL_GetData(bone).GetParentID();
		}
		return false;
	}
}
