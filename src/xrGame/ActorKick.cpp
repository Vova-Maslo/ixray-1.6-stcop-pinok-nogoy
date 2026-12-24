#include "StdAfx.h"
#include "ActorKick.h"

#include "Actor.h"
#include "ActorCondition.h"
#include "ActorEffector.h"
#include "CustomMonster.h"
#include "Entity.h"
#include "entity_alive.h"
#include "Hit.h"
#include "Inventory.h"
#include "Level.h"
#include "player_hud.h"
#include "PhysicsShellHolder.h"
#include "UIGameCustom.h"
#include "../Include/xrRender/Kinematics.h"
#include "../Include/xrRender/RenderVisual.h"
#include "../xrEngine/bone.h"
#include "../xrEngine/CameraBase.h"
#include "../xrEngine/Effector.h"
#include "../xrEngine/XR_IOConsole.h"
#include "../xrPhysics/PhysicsShell.h"

namespace
{
	const ECamEffectorType	KICK_CAM_EFFECTOR	= (ECamEffectorType)0x4B43;
	const float				CHAMBER_TIME		= 0.12f;

	// A pose of the animation. Directions of the thigh, the shin and the foot of the kicking
	// leg are in the space of the actor's view heading (x - right, y - up, z - forward).
	struct SPose
	{
		float	time;
		float	weight;
		Fvector	thigh;
		Fvector	shin;
		Fvector	foot;
		float	aim;		// how much the leg follows the height of the target
		float	turn;		// the body turns around, degrees, positive - to the right
		float	lean_back;	// torso, third person, degrees
		float	lean_side;	// torso, third person, degrees, positive - to the right
		bool	snap;		// accelerates into this pose
	};

	// Mae geri: the knee is up, the hips are pushed forward and the shin snaps out,
	// the torso stays upright, only slightly back
	const SPose MAE_POSES[] =
	{
		//	time	weight	thigh					shin					foot					aim		turn	back	side	snap
		{	0.00f,	1.f,	{ 0.08f,-0.15f, 1.00f},	{0.00f,-1.00f,-0.15f},	{0.00f, 0.20f, 1.00f},	0.3f,	  0.f,	 4.f,	 0.f,	false	},
		{	0.10f,	1.f,	{-0.10f, 0.00f, 1.00f},	{-0.08f, 0.10f, 1.00f},	{0.00f, 1.00f, 0.25f},	1.0f,	  0.f,	12.f,	 0.f,	true	},
		{	0.20f,	1.f,	{-0.10f, 0.05f, 1.00f},	{-0.08f, 0.14f, 1.00f},	{0.00f, 1.00f, 0.15f},	1.0f,	  0.f,	13.f,	 0.f,	false	},
		{	0.34f,	1.f,	{ 0.05f,-0.30f, 1.00f},	{0.00f,-1.00f,-0.05f},	{0.00f, 0.30f, 1.00f},	0.3f,	  0.f,	 4.f,	 0.f,	false	},
		{	0.54f,	0.f,	{ 0.00f,-1.00f, 0.10f},	{0.00f,-1.00f,-0.10f},	{0.00f,-0.30f, 1.00f},	0.0f,	  0.f,	 0.f,	 0.f,	false	},
	};

	// Fumikomi: the knee goes high and the heel drives straight down with the body weight
	const SPose STOMP_POSES[] =
	{
		{	0.00f,	1.f,	{ 0.05f, 0.10f, 1.00f},	{0.00f,-1.00f, 0.00f},	{0.00f, 0.00f, 1.00f},	0.f,	0.f,	 3.f,	0.f,	false	},
		{	0.08f,	1.f,	{ 0.05f, 0.55f, 0.85f},	{0.00f,-1.00f, 0.20f},	{0.00f, 0.20f, 1.00f},	0.f,	0.f,	 6.f,	0.f,	false	},
		{	0.17f,	1.f,	{-0.05f,-0.85f, 0.55f},	{0.00f,-1.00f, 0.10f},	{0.00f,-0.10f, 1.00f},	0.f,	0.f,	-14.f,	0.f,	true	},
		{	0.30f,	1.f,	{-0.05f,-0.85f, 0.55f},	{0.00f,-1.00f, 0.08f},	{0.00f,-0.10f, 1.00f},	0.f,	0.f,	-15.f,	0.f,	false	},
		{	0.56f,	0.f,	{ 0.00f,-1.00f, 0.10f},	{0.00f,-1.00f,-0.10f},	{0.00f,-0.30f, 1.00f},	0.f,	0.f,	 0.f,	0.f,	false	},
	};

	// Yoko geri kekomi: the knee goes across the body, the support foot pivots away, the hips
	// open and the heel thrusts along a straight line with the foot blade (sokuto), the torso
	// leans away; the head keeps looking at the target
	const SPose YOKO_POSES[] =
	{
		{	0.00f,	1.f,	{ 0.08f,-0.10f, 1.00f},	{0.00f,-1.00f,-0.15f},	{ 0.00f, 0.20f, 1.00f},	0.3f,	  0.f,	 0.f,	  0.f,	false	},
		{	0.10f,	1.f,	{-0.30f, 0.45f, 0.85f},	{0.60f,-0.70f,-0.40f},	{-0.70f, 0.10f, 0.70f},	0.6f,	-50.f,	 6.f,	-14.f,	false	},
		{	0.20f,	1.f,	{-0.02f, 0.08f, 1.00f},	{-0.02f, 0.08f, 1.00f},	{-1.00f, 0.25f, 0.10f},	1.0f,	-85.f,	10.f,	-30.f,	true	},
		{	0.36f,	1.f,	{-0.02f, 0.10f, 1.00f},	{-0.02f, 0.10f, 1.00f},	{-1.00f, 0.25f, 0.10f},	1.0f,	-85.f,	10.f,	-30.f,	false	},
		{	0.50f,	1.f,	{-0.20f, 0.20f, 0.95f},	{0.40f,-0.80f,-0.30f},	{-0.60f, 0.10f, 0.80f},	0.4f,	-45.f,	 4.f,	-12.f,	false	},
		{	0.70f,	0.f,	{ 0.00f,-1.00f, 0.10f},	{0.00f,-1.00f,-0.10f},	{ 0.00f,-0.30f, 1.00f},	0.0f,	  0.f,	 0.f,	  0.f,	false	},
	};

	// Ushiro mawashi geri: the head turns first, the back goes to the target and the almost
	// straight leg hooks around from the left to the right, striking with the heel
	const SPose USHIRO_POSES[] =
	{
		{	0.00f,	1.f,	{ 0.08f,-0.15f, 1.00f},	{ 0.00f,-1.00f,-0.15f},	{ 0.00f, 0.20f, 1.00f},	0.0f,	  0.f,	 0.f,	  0.f,	false	},
		{	0.14f,	1.f,	{ 0.30f,-0.80f,-0.50f},	{ 0.20f,-1.00f,-0.40f},	{ 0.50f,-0.30f,-0.80f},	0.0f,	140.f,	 0.f,	 -8.f,	false	},
		{	0.27f,	1.f,	{-0.95f,-0.20f,-0.20f},	{-0.90f,-0.10f,-0.40f},	{-0.30f, 0.20f,-1.00f},	0.3f,	225.f,	 6.f,	-22.f,	false	},
		{	0.38f,	1.f,	{-0.80f, 0.15f, 0.60f},	{-0.85f, 0.15f, 0.50f},	{-0.50f, 0.40f,-0.75f},	0.8f,	280.f,	12.f,	-30.f,	false	},
		{	0.45f,	1.f,	{ 0.00f, 0.08f, 1.00f},	{-0.05f, 0.08f, 1.00f},	{-0.90f, 0.40f, 0.15f},	1.0f,	300.f,	14.f,	-32.f,	false	},
		{	0.54f,	1.f,	{ 0.75f, 0.05f, 0.65f},	{ 0.80f,-0.25f, 0.50f},	{-0.50f, 0.30f, 0.80f},	0.7f,	325.f,	 8.f,	-20.f,	false	},
		{	0.70f,	1.f,	{ 0.30f,-0.35f, 0.90f},	{ 0.00f,-1.00f, 0.05f},	{ 0.00f, 0.20f, 1.00f},	0.2f,	360.f,	 0.f,	 -4.f,	false	},
		{	0.90f,	0.f,	{ 0.00f,-1.00f, 0.10f},	{ 0.00f,-1.00f,-0.10f},	{ 0.00f,-0.30f, 1.00f},	0.0f,	360.f,	 0.f,	  0.f,	false	},
	};

	// The movement of the head, see SKickCamera for the units
	struct SCamPose
	{
		float		time;
		SKickCamera	c;
	};

	const SCamPose MAE_CAMERA[] =
	{
		//			pitch	yaw		roll	forward	side	up		fov
		{ 0.00f, {	-0.5f,	 0.0f,	 0.2f,	-0.010f, 0.00f,	-0.015f,  0.0f	} },
		{ 0.10f, {	 1.2f,	 0.3f,	-0.8f,	 0.055f, 0.00f,	-0.005f,  2.0f	} },
		{ 0.22f, {	 0.9f,	 0.2f,	-0.6f,	 0.040f, 0.00f,	-0.005f,  1.0f	} },
		{ 0.38f, {	-0.4f,	 0.0f,	 0.2f,	 0.010f, 0.00f,	-0.020f,  0.0f	} },
		{ 0.54f, {	 0.0f,	 0.0f,	 0.0f,	 0.000f, 0.00f,	 0.000f,  0.0f	} },
	};

	const SCamPose STOMP_CAMERA[] =
	{
		{ 0.00f, {	 0.0f,	 0.0f,	 0.0f,	 0.000f, 0.00f,	 0.000f,  0.0f	} },
		{ 0.08f, {	 1.0f,	 0.0f,	-1.0f,	 0.000f, -0.03f, 0.040f,  0.0f	} },
		{ 0.17f, {	-4.0f,	 0.0f,	 0.3f,	 0.070f, 0.00f,	-0.120f,  1.5f	} },
		{ 0.32f, {	-3.0f,	 0.0f,	 0.2f,	 0.050f, 0.00f,	-0.080f,  0.5f	} },
		{ 0.56f, {	 0.0f,	 0.0f,	 0.0f,	 0.000f, 0.00f,	 0.000f,  0.0f	} },
	};

	// the head moves away from the kick together with the torso, the view stays on the target
	const SCamPose YOKO_CAMERA[] =
	{
		{ 0.00f, {	 0.0f,	 0.0f,	 0.0f,	 0.000f,  0.00f,  0.000f,  0.0f	} },
		{ 0.10f, {	 0.0f,	-0.5f,	-3.0f,	-0.020f, -0.07f, -0.010f,  0.0f	} },
		{ 0.20f, {	 0.8f,	 0.0f,	-7.0f,	-0.050f, -0.15f, -0.050f,  2.5f	} },
		{ 0.36f, {	 0.6f,	 0.0f,	-6.0f,	-0.045f, -0.14f, -0.045f,  1.5f	} },
		{ 0.50f, {	 0.0f,	 0.0f,	-2.5f,	-0.015f, -0.06f, -0.015f,  0.0f	} },
		{ 0.70f, {	 0.0f,	 0.0f,	 0.0f,	 0.000f,  0.00f,  0.000f,  0.0f	} },
	};

	// a full turn over the right shoulder, the eyes are back on the target before the heel
	const SCamPose USHIRO_CAMERA[] =
	{
		{ 0.00f, {	 0.0f,	  0.f,	 0.0f,	 0.000f,  0.00f,  0.000f,  0.0f	} },
		{ 0.10f, {	-3.0f,	 75.f,	-2.0f,	 0.000f, -0.02f, -0.020f,  1.0f	} },
		{ 0.22f, {	-4.0f,	190.f,	-4.0f,	-0.020f, -0.05f, -0.040f,  3.0f	} },
		{ 0.33f, {	-3.0f,	305.f,	-6.0f,	-0.040f, -0.09f, -0.045f,  4.0f	} },
		{ 0.42f, {	 0.0f,	360.f,	-8.0f,	-0.060f, -0.11f, -0.040f,  3.0f	} },
		{ 0.54f, {	 0.5f,	360.f,	-7.0f,	-0.050f, -0.10f, -0.035f,  1.5f	} },
		{ 0.70f, {	-0.5f,	360.f,	-2.0f,	-0.010f, -0.03f, -0.015f,  0.0f	} },
		{ 0.90f, {	 0.0f,	360.f,	 0.0f,	 0.000f,  0.00f,  0.000f,  0.0f	} },
	};

	struct STechnique
	{
		const SPose*	poses;
		u32				pose_count;
		const SCamPose*	camera;
		u32				camera_count;
		float			hit_begin;	// the foot reaches the target
		float			hit_end;	// the leg goes back
		float			drop;		// how much lower the first person legs are
		LPCSTR			hit_bone;
	};

#define KICK_TECHNIQUE(poses, camera, begin, end, drop, bone) \
	{ poses, u32(sizeof(poses) / sizeof(poses[0])), camera, u32(sizeof(camera) / sizeof(camera[0])), begin, end, drop, bone }

	const STechnique TECHNIQUES[CActorKick::eTechniqueCount] =
	{
		KICK_TECHNIQUE(STOMP_POSES,		STOMP_CAMERA,	0.15f, 0.24f, 0.34f,	"bip01_spine1"),
		KICK_TECHNIQUE(MAE_POSES,		MAE_CAMERA,		0.08f, 0.18f, 0.f,		"bip01_r_calf"),
		KICK_TECHNIQUE(MAE_POSES,		MAE_CAMERA,		0.08f, 0.18f, 0.f,		"bip01_spine1"),
		KICK_TECHNIQUE(YOKO_POSES,		YOKO_CAMERA,	0.17f, 0.30f, 0.f,		"bip01_head"),
		KICK_TECHNIQUE(USHIRO_POSES,	USHIRO_CAMERA,	0.43f, 0.50f, 0.f,		"bip01_head"),
	};
#undef KICK_TECHNIQUE

	float Smooth(float t)
	{
		return t * t * (3.f - 2.f * t);
	}

	float Mix(float a, float b, float t)
	{
		return a + (b - a) * t;
	}

	// index of the segment and the position inside of it
	template <typename T>
	u32 FindSegment(const T* keys, u32 count, float time, float& t)
	{
		u32 i = 0;
		while (i + 2 < count && time > keys[i + 1].time)
			++i;

		t = (time - keys[i].time) / (keys[i + 1].time - keys[i].time);
		clamp(t, 0.f, 1.f);
		return i;
	}

	SPose SamplePose(CActorKick::ETechnique technique, float time)
	{
		const STechnique& info = TECHNIQUES[technique];
		float t;
		const u32 i = FindSegment(info.poses, info.pose_count, time, t);
		const SPose& a = info.poses[i];
		const SPose& b = info.poses[i + 1];
		t = b.snap ? t * t * (2.f - t) : Smooth(t);

		SPose R;
		R.time		= time;
		R.weight	= Mix(a.weight, b.weight, t);
		R.thigh.lerp(a.thigh, b.thigh, t);
		R.shin.lerp(a.shin, b.shin, t);
		R.foot.lerp(a.foot, b.foot, t);
		R.aim		= Mix(a.aim, b.aim, t);
		R.turn		= Mix(a.turn, b.turn, t);
		R.lean_back	= Mix(a.lean_back, b.lean_back, t);
		R.lean_side	= Mix(a.lean_side, b.lean_side, t);
		R.snap		= false;
		return R;
	}

	float TechniqueLength(CActorKick::ETechnique technique)
	{
		const STechnique& info = TECHNIQUES[technique];
		return info.poses[info.pose_count - 1].time;
	}

	// shortest arc rotation from direction a to direction b, applied to the vector v
	void RotateArc(Fvector& v, const Fvector& a, const Fvector& b)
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

	void RotateSubtree(IKinematics& K, u16 bone, const Fvector& pivot, const Fvector& from, const Fvector& to)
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
	void AimBone(IKinematics& K, u16 bone, u16 child, const Fvector& wanted, float weight)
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

	bool IsInSubtree(IKinematics& K, u16 bone, u16 root)
	{
		while (bone != BI_NONE)
		{
			if (bone == root)
				return true;
			bone = K.LL_GetData(bone).GetParentID();
		}
		return false;
	}

	// turns the whole skeleton around the vertical axis through the pivot
	void TurnBody(IKinematics& K, const Fvector& pivot, float angle)
	{
		const float c = _cos(angle);
		const float s = _sin(angle);
		const auto turn = [c, s](Fvector& v)
		{
			const float x = v.x;
			v.x = x * c + v.z * s;
			v.z = -x * s + v.z * c;
		};

		for (u16 i = 0; i < K.LL_BoneCount(); ++i)
		{
			CBoneInstance& instance = K.LL_GetBoneInstance(i);
			Fmatrix& M = instance.mTransform;
			turn(M.i);
			turn(M.j);
			turn(M.k);

			Fvector offset;
			offset.sub(M.c, pivot);
			turn(offset);
			M.c.add(pivot, offset);

			instance.mRenderTransform.mul_43(M, K.LL_GetData(i).m2b_transform);
		}
	}

	// shrinks the bone and everything attached to it into the point
	void FoldBones(IKinematics& K, u16 bone, const Fvector& center)
	{
		CBoneInstance& instance = K.LL_GetBoneInstance(bone);
		instance.mTransform.scale(0.001f, 0.001f, 0.001f);
		instance.mTransform.c = center;
		instance.mRenderTransform.mul_43(instance.mTransform, K.LL_GetData(bone).m2b_transform);
	}

	// rotates the orthogonal pair of vectors, a goes towards b
	void TurnPair(Fvector& a, Fvector& b, float angle)
	{
		const Fvector old_a = a;
		const Fvector old_b = b;
		a.mul(old_a, _cos(angle)).mad(old_b, _sin(angle));
		b.mul(old_b, _cos(angle)).mad(old_a, -_sin(angle));
	}

	// height of a creature above its own feet, low for a lying one
	float CreatureHeight(CObject& object)
	{
		if (IKinematics* K = PKinematics(object.Visual()))
		{
			const u16 head = K->LL_BoneID("bip01_head");
			if (head != BI_NONE)
			{
				K->CalculateBones();
				Fvector position;
				object.XFORM().transform_tiny(position, K->LL_GetTransform(head).c);
				return position.y - object.Position().y;
			}
		}

		Fvector center;
		object.Center(center);
		return 2.f * (center.y - object.Position().y);
	}

	class CKickCameraEffector : public CEffectorCam
	{
		CActorKick&		m_kick;
		float			m_fov_added;

	public:
		CKickCameraEffector(CActorKick& kick) :
			CEffectorCam(KICK_CAM_EFFECTOR, 1000.f), m_kick(kick), m_fov_added(0.f) {}

		virtual BOOL ProcessCam(SCamEffectorInfo& info) override
		{
			if (!m_kick.IsActive())
				return FALSE;

			const SKickCamera key = m_kick.Camera();
			const float scale = m_kick.CameraScale();

			// the head moves relative to the view before any turning, and never into a wall
			Fvector right;
			right.crossproduct(info.n, info.d).normalize();

			Fvector offset;
			offset.mul(info.d, key.forward);
			offset.mad(right, key.side);
			offset.y += key.up;
			offset.mul(scale);

			const float length = offset.magnitude();
			if (length > 0.001f)
			{
				const float margin = 0.2f;
				Fvector dir;
				dir.div(offset, length);
				collide::rq_result R;
				if (Level().ObjectSpace.RayPick(info.p, dir, length + margin, collide::rqtStatic, R, Level().CurrentEntity()))
					offset.mul(_max(0.f, R.range - margin) / length);
				info.p.add(offset);
			}

			// the spin is a part of the technique, the rest can be scaled down
			const float yaw = m_kick.CameraScale() > 0.f ? key.yaw : 0.f;

			TurnPair(info.d, info.n, deg2rad(key.pitch * scale));
			right.crossproduct(info.n, info.d).normalize();
			TurnPair(info.n, right, deg2rad(key.roll * scale));

			// turn around the vertical axis, so that the horizon stays level during a spin
			Fmatrix turn;
			turn.rotateY(deg2rad(yaw));
			turn.transform_dir(info.d);
			turn.transform_dir(info.n);
			turn.transform_dir(right);
			info.r = right;

			// the camera manager keeps the field of view between frames and blends it
			// back to the normal one, so only the change has to be added
			float blend = 10.f * Device.fTimeDelta;
			clamp(blend, 0.f, 1.f);
			const float fov = key.fov * m_kick.CameraFovScale();
			info.fFov += fov - m_fov_added * (1.f - blend);
			m_fov_added = fov;

			return TRUE;
		}
	};
}

CActorKick::CActorKick(CActor& actor) :
	m_actor(actor),
	m_state(eIdle),
	m_technique(eMaeChudan),
	m_time(0.f),
	m_hold(0.f),
	m_pending(0.f),
	m_cooldown(0.f),
	m_charge(0.f),
	m_aim_pitch(0.f),
	m_connected(false),
	m_connect_time(0.f),
	m_legs(nullptr)
{
	Load();
}

CActorKick::~CActorKick()
{
	ReleaseLegs();
	m_swing_sound.destroy();
	m_spin_sound.destroy();
	m_stomp_sound.destroy();
	for (ref_sound& sound : m_hit_sounds)
		sound.destroy();
}

void CActorKick::Load()
{
	const auto read = [](LPCSTR line, float def) -> float
	{
		return READ_IF_EXISTS(pGameGlobals, r_float, "actor_kick", line, def);
	};

	m_range					= read("range", 2.0f);
	m_cone_cos				= _cos(deg2rad(read("cone_angle", 35.f)));
	m_kill_power			= read("kill_power", 100.f);
	m_hit_impulse			= read("hit_impulse", 200.f);
	m_launch_speed			= read("launch_speed", 12.f);
	m_charge_launch_speed	= _max(read("charge_launch_speed", 26.f), m_launch_speed);
	m_launch_min_up			= read("launch_min_up", 0.3f);
	m_object_power			= read("object_power", 0.5f);
	m_object_impulse		= read("object_impulse", 350.f);
	m_power_cost			= read("power_cost", 0.01f);
	m_overweight_cost		= read("overweight_power_cost", 0.05f);
	m_overweight_growth		= read("overweight_power_growth", 0.2f);
	m_cam_scale				= read("cam_scale", 1.f);
	m_cam_fov_scale			= read("cam_fov_scale", 1.f);
	m_delay					= read("delay", 0.1f);
	m_speed					= _max(read("speed", 1.f), 0.1f);
	m_view_forward			= read("view_forward", 0.15f);
	m_view_up				= read("view_up", 0.22f);
	m_tap_time				= read("tap_time", 0.2f);
	m_double_tap_time		= read("double_tap_time", 0.2f);
	m_charge_time			= _max(read("charge_time", 2.5f), m_tap_time + 0.1f);
	m_spin_space			= read("spin_space", 1.0f);

	const auto sound = [](ref_sound& S, LPCSTR line, LPCSTR def)
	{
		LPCSTR name = READ_IF_EXISTS(pGameGlobals, r_string, "actor_kick", line, def);
		S.create(name, st_Effect, sg_SourceType);
	};
	sound(m_swing_sound,	"snd_swing",	"actor\\kick_swing");
	sound(m_spin_sound,		"snd_spin",		"actor\\kick_spin");
	sound(m_stomp_sound,	"snd_stomp",	"actor\\kick_stomp");
	sound(m_hit_sounds[0],	"snd_hit_1",	"actor\\kick_hit_1");
	sound(m_hit_sounds[1],	"snd_hit_2",	"actor\\kick_hit_2");
	sound(m_hit_sounds[2],	"snd_hit_3",	"actor\\kick_hit_3");
}

float CActorKick::PowerCost() const
{
	const float max_weight	= m_actor.MaxCarryWeight();
	const float ratio		= (max_weight > 0.f) ? m_actor.inventory().TotalWeight() / max_weight : 0.f;

	if (ratio <= 1.f)
		return m_power_cost;

	// overweight: the more, the harder to lift the leg
	return _min(m_overweight_cost + m_overweight_growth * (ratio - 1.f), 1.f);
}

bool CActorKick::CanKick() const
{
	return m_actor.g_Alive() && !m_actor.Holder()
		&& !(m_actor.GetMovementState(ACTOR_DEFS::eReal) & ACTOR_DEFS::mcClimb)
		// too exhausted to kick
		&& m_actor.conditions().GetPower() >= PowerCost();
}

void CActorKick::Press()
{
	if (m_state == ePending)
	{
		// double press - the spinning kick, if there is room for it
		if (CheckSpace(eUshiro) == eUshiro)
		{
			m_technique	= eUshiro;
			m_state		= eCharging;
			m_hold		= CHAMBER_TIME;		// the knee is already up
			m_charge	= 0.f;
		}
		else
		{
			Strike();
		}
		return;
	}

	if (m_state != eIdle || m_cooldown > 0.f || !CanKick())
		return;

	m_state			= eCharging;
	m_hold			= 0.f;
	m_time			= 0.f;
	m_charge		= 0.f;
	m_connected		= false;
	m_technique		= ChooseTechnique(m_aim_pitch);
	AddCameraEffector();
}

void CActorKick::Release()
{
	if (m_state != eCharging)
		return;

	// a short press may be the first of a double one
	if (m_technique != eUshiro && m_hold < m_tap_time)
	{
		m_state		= ePending;
		m_pending	= m_double_tap_time;
		return;
	}

	Strike();
}

void CActorKick::AddCameraEffector()
{
	if (m_actor.HasCameraEffector())
	{
		m_actor.Cameras().RemoveCamEffector(KICK_CAM_EFFECTOR);
		m_actor.Cameras().AddCamEffector(new CKickCameraEffector(*this));
	}
}

void CActorKick::AimRay(Fvector& origin, Fvector& dir) const
{
	origin	= m_actor.cam_Active()->Position();
	dir		= m_actor.cam_Active()->Direction();

	// third person cameras are behind the actor, kick from his head
	if (m_actor.active_cam() != eacFirstEye)
	{
		origin = m_actor.Position();
		origin.y += 1.6f;
		if (m_actor.active_cam() == eacFreeLook)
			dir = m_actor.XFORM().k;
	}
	dir.normalize();
}

// by what the actor looks at: the floor, the knees, the body or the head
CActorKick::ETechnique CActorKick::ChooseTechnique(float& aim_pitch) const
{
	Fvector origin, dir;
	AimRay(origin, dir);
	const float pitch = asin(_max(-1.f, _min(1.f, dir.y)));

	Fvector hip = m_actor.Position();
	hip.y += 1.f;

	// height of the leg towards a point at the distance along the view
	const auto pitch_to = [&](const Fvector& point)
	{
		Fvector to;
		to.sub(point, hip);
		const float flat = _sqrt(to.x * to.x + to.z * to.z);
		float result = atan2(to.y, _max(flat, 0.7f));
		clamp(result, -0.75f, 0.6f);
		return result;
	};

	collide::rq_result R;
	if (Level().ObjectSpace.RayPick(origin, dir, m_range + 0.7f, collide::rqtBoth, R, &m_actor) && R.O)
	{
		CGameObject* object = R.O->cast_game_object();
		if (object && object->cast_entity_alive())
		{
			Fvector point;
			point.mad(origin, dir, R.range);
			aim_pitch = pitch_to(point);

			const float height	= CreatureHeight(*R.O);
			const float hit		= point.y - R.O->Position().y;

			if (height < 0.5f)
				return eStomp;		// lying: wounded or a corpse
			if (height < 1.1f)
				return eMaeGedan;	// small creatures
			if (hit > height - 0.25f)
				return eYoko;
			if (hit > height * 0.47f)
				return eMaeChudan;
			return eMaeGedan;
		}
	}

	Fvector point;
	point.mad(origin, dir, 1.3f);
	aim_pitch = pitch_to(point);

	if (pitch < -0.9f)
		return eStomp;
	if (pitch < -0.5f)
		return eMaeGedan;
	if (pitch < -0.12f)
		return eMaeChudan;
	return eYoko;
}

// no walls, doors or things between the points, creatures do not count
bool CActorKick::IsFree(const Fvector& from, const Fvector& dir, float distance) const
{
	collide::rq_result R;
	if (!Level().ObjectSpace.RayPick(from, dir, distance, collide::rqtBoth, R, &m_actor))
		return true;

	CGameObject* object = R.O ? R.O->cast_game_object() : nullptr;
	return object && object->cast_entity_alive();
}

// a technique which would push the head or swing the leg into a wall is replaced
CActorKick::ETechnique CActorKick::CheckSpace(ETechnique technique) const
{
	const Fvector position = m_actor.Position();

	Fvector forward = m_actor.cam_Active()->Direction();
	forward.y = 0.f;
	if (forward.magnitude() < 0.01f)
		forward = m_actor.XFORM().k;
	forward.normalize();

	if (technique == eUshiro)
	{
		// the leg swings all around the actor
		for (u32 i = 0; i < 8; ++i)
		{
			const float angle = PI_MUL_2 * float(i) / 8.f;
			Fvector dir;
			dir.set(forward.x * _cos(angle) + forward.z * _sin(angle), 0.f, forward.z * _cos(angle) - forward.x * _sin(angle));

			for (float height : { 0.6f, 1.45f })
			{
				Fvector from = position;
				from.y += height;
				if (!IsFree(from, dir, m_spin_space))
					return eMaeChudan;
			}
		}
	}
	else if (technique == eYoko)
	{
		// the head and the torso go back and to the left
		Fvector from = position;
		from.y += 1.55f;
		Fvector back, left;
		back.invert(forward);
		left.set(-forward.z, 0.f, forward.x);
		if (!IsFree(from, back, 0.45f) || !IsFree(from, left, 0.55f))
			return eMaeChudan;
	}

	return technique;
}

void CActorKick::Strike()
{
	const float power_cost = PowerCost();
	if (!CanKick())
	{
		Finish();
		return;
	}
	m_actor.conditions().ChangePower(-power_cost);

	if (m_technique != eUshiro)
		m_technique = CheckSpace(ChooseTechnique(m_aim_pitch));
	else
	{
		float pitch = 0.f;
		ChooseTechnique(pitch);
		m_aim_pitch = _max(pitch, -0.1f);
		// something may have come into the way while charging
		if (CheckSpace(eUshiro) != eUshiro)
			m_technique = eMaeChudan;
	}

	m_state			= eStriking;
	m_time			= 0.f;
	m_connected		= false;

	ref_sound& swing = (m_technique == eUshiro) ? m_spin_sound : m_swing_sound;
	swing.play(&m_actor, sm_2D);
	swing.set_frequency(1.f - 0.12f * m_charge);
}

void CActorKick::Finish()
{
	m_state		= eIdle;
	m_cooldown	= m_delay;
	m_charge	= 0.f;

	// drop the posed bones
	if (IKinematics* K = PKinematics(m_actor.Visual()))
		K->CalculateBones_Invalidate();
}

void CActorKick::Update()
{
	UpdateVictims();

	if (m_cooldown > 0.f)
		m_cooldown -= Device.fTimeDelta;

	if (!IsActive())
		return;

	if (!m_actor.g_Alive() || m_actor.Holder() || (m_actor.GetMovementState(ACTOR_DEFS::eReal) & ACTOR_DEFS::mcClimb))
	{
		Reset();
		return;
	}

	if (m_state == eCharging)
	{
		m_hold += Device.fTimeDelta;
		m_charge = (m_hold - m_tap_time) / (m_charge_time - m_tap_time);
		clamp(m_charge, 0.f, 1.f);

		// the technique follows the view while the knee is up
		if (m_technique != eUshiro)
			m_technique = ChooseTechnique(m_aim_pitch);

		// the release of the key may be lost when a menu or the console opens
		if (Console->bVisible || (CurrentGameUI() && CurrentGameUI()->TopInputReceiver()) || m_hold > 10.f)
			Release();
	}
	else if (m_state == ePending)
	{
		m_hold += Device.fTimeDelta;
		m_pending -= Device.fTimeDelta;
		if (m_pending <= 0.f)
			Strike();
	}
	else
	{
		const float previous = m_time;
		m_time += Device.fTimeDelta * m_speed;

		const STechnique& info = TECHNIQUES[m_technique];

		// the damage only while the foot is out, even if a frame jumps over this time
		if (!m_connected && m_time >= info.hit_begin && previous <= info.hit_end)
		{
			if (TryHit())
			{
				m_connected		= true;
				m_connect_time	= m_time;
			}
			else if (m_time >= info.hit_end)
				HitWall();
		}

		if (m_time >= TechniqueLength(m_technique))
			Finish();
	}
}

void CActorKick::Reset()
{
	if (IsActive() && m_actor.HasCameraEffector())
		m_actor.Cameras().RemoveCamEffector(KICK_CAM_EFFECTOR);

	m_state		= eIdle;
	m_cooldown	= 0.f;
	m_charge	= 0.f;
	m_victims.clear();
	ReleaseLegs();
}

float CActorKick::Weight() const
{
	switch (m_state)
	{
	case eCharging:
	case ePending:
		return Smooth(_min(m_hold / CHAMBER_TIME, 1.f));
	case eStriking:
		return SamplePose(m_technique, m_time).weight;
	default:
		return 0.f;
	}
}

SKickCamera CActorKick::Camera() const
{
	SKickCamera result = { 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f };

	// gathering strength: the body sinks and the view narrows a bit, full charge trembles
	float tension = m_charge;
	if (m_state == eStriking)
		tension *= 1.f - _min(m_time / 0.12f, 1.f);

	result.pitch	= -1.2f * tension;
	result.up		= -0.04f * tension;
	result.fov		= -3.f * tension;
	if (m_charge >= 1.f && m_state == eCharging)
	{
		result.roll		= 0.25f * _sin(m_hold * 47.f);
		result.pitch	+= 0.2f * _sin(m_hold * 61.f);
	}

	if (m_state != eStriking)
		return result;

	const STechnique& info = TECHNIQUES[m_technique];
	float t;
	const u32 i = FindSegment(info.camera, info.camera_count, m_time, t);
	const SKickCamera& a = info.camera[i].c;
	const SKickCamera& b = info.camera[i + 1].c;
	t = Smooth(t);

	const float strength = 1.f + 0.4f * m_charge;
	result.pitch	+= Mix(a.pitch, b.pitch, t) * strength;
	result.yaw		+= Mix(a.yaw, b.yaw, t);
	result.roll		+= Mix(a.roll, b.roll, t);
	result.forward	+= Mix(a.forward, b.forward, t) * strength;
	result.side		+= Mix(a.side, b.side, t);
	result.up		+= Mix(a.up, b.up, t);
	result.fov		+= Mix(a.fov, b.fov, t) * strength;

	// the blow: a short damped shake, stronger for a charged kick
	const float after = m_time - m_connect_time;
	if (m_connected && after > 0.f && after < 0.3f)
	{
		const float damp = exp(-after * 13.f) * (0.3f - after) / 0.3f * (1.f + m_charge);

		result.pitch	+= 0.9f * _sin(after * 62.f) * damp;
		result.roll		+= 0.6f * _sin(after * 39.f) * damp;
		result.forward	-= 0.03f * _sin(after * 28.f) * damp;
		result.fov		-= 1.5f * _sin(after * 24.f) * damp;
	}

	return result;
}

bool CActorKick::IsVictim(u16 id) const
{
	for (const SVictim& victim : m_victims)
	{
		if (victim.id == id)
			return true;
	}
	return false;
}

bool CActorKick::TryHit()
{
	Fvector origin, dir;
	AimRay(origin, dir);

	u16		bone = BI_NONE;
	Fvector	bone_pos = { 0.f, 0.f, 0.f };
	Fvector	point;

	CObject* target = FindTarget(origin, dir, bone, bone_pos, point);
	if (m_technique == eStomp)
	{
		CGameObject* object = target ? target->cast_game_object() : nullptr;
		CEntityAlive* entity = object ? object->cast_entity_alive() : nullptr;
		if (!entity || !entity->g_Alive())
		{
			if (CObject* lying = FindLyingTarget(origin, bone, bone_pos, point))
				target = lying;
		}
	}

	if (!target)
		return false;

	HitTarget(*target, dir, bone, bone_pos);
	PlayHit(point);
	return true;
}

// the leg was not stopped by anybody, maybe by the wall or the floor
void CActorKick::HitWall()
{
	Fvector origin, dir;
	AimRay(origin, dir);

	// the stomp reaches the floor anyway
	if (m_technique == eStomp)
	{
		origin = m_actor.Position();
		Fvector forward = { dir.x, 0.f, dir.z };
		if (forward.magnitude() > 0.01f)
			origin.mad(forward.normalize(), 0.6f);
		m_stomp_sound.play_at_pos(&m_actor, origin);
		m_connected		= true;
		m_connect_time	= m_time;
		return;
	}

	collide::rq_result R;
	if (!Level().ObjectSpace.RayPick(origin, dir, m_range * 0.75f, collide::rqtStatic, R, &m_actor))
		return;

	Fvector point;
	point.mad(origin, dir, R.range);
	m_connected		= true;
	m_connect_time	= m_time;
	m_stomp_sound.play_at_pos(&m_actor, point);
}

void CActorKick::PlayHit(const Fvector& point)
{
	ref_sound& sound = m_hit_sounds[::Random.randI(3)];
	sound.play_at_pos(&m_actor, point);
	sound.set_frequency(::Random.randF(0.96f, 1.04f) - 0.1f * m_charge);
	sound.set_volume(0.85f + 0.15f * m_charge);

	if (m_technique == eStomp)
		m_stomp_sound.play_at_pos(&m_actor, point);
}

// a lying creature in front of the feet, which the crosshair has missed
CObject* CActorKick::FindLyingTarget(const Fvector& origin, u16& bone, Fvector& bone_pos, Fvector& point)
{
	Fvector forward = m_actor.cam_Active()->Direction();
	forward.y = 0.f;
	if (forward.magnitude() < 0.01f)
		forward = m_actor.XFORM().k;
	forward.normalize();

	Fvector foot = m_actor.Position();
	foot.mad(forward, 0.7f);

	m_nearest.clear();
	Level().ObjectSpace.GetNearest(m_nearest, foot, 2.f, &m_actor);

	CObject*	best = nullptr;
	float		best_distance = 0.8f;

	for (CObject* object : m_nearest)
	{
		if (!object || object->getDestroy())
			continue;

		CGameObject* game_object = object->cast_game_object();
		CEntityAlive* entity = game_object ? game_object->cast_entity_alive() : nullptr;
		IKinematics* K = entity ? PKinematics(object->Visual()) : nullptr;
		if (!K || CreatureHeight(*object) > 0.6f)
			continue;

		K->CalculateBones();
		for (LPCSTR name : { "bip01_head", "bip01_spine1", "bip01_pelvis" })
		{
			const u16 id = K->LL_BoneID(name);
			if (id == BI_NONE)
				continue;

			Fvector position;
			object->XFORM().transform_tiny(position, K->LL_GetTransform(id).c);
			if (_abs(position.y - foot.y) > 0.9f)
				continue;

			const float dx = position.x - foot.x;
			const float dz = position.z - foot.z;
			const float distance = _sqrt(dx * dx + dz * dz);
			if (distance >= best_distance)
				continue;

			// not through walls and floors
			Fvector to;
			to.sub(position, origin);
			const float length = to.magnitude();
			collide::rq_result wall;
			if (length > 0.3f && Level().ObjectSpace.RayPick(origin, to.div(length), length - 0.25f, collide::rqtStatic, wall, &m_actor))
				continue;

			best			= object;
			best_distance	= distance;
			bone			= id;
			point			= position;
			bone_pos.set(0.f, 0.f, 0.f);
		}
	}

	return best;
}

CObject* CActorKick::FindTarget(const Fvector& origin, const Fvector& dir, u16& bone, Fvector& bone_pos, Fvector& point)
{
	// exactly what is in the crosshair
	CObject*	aimed = nullptr;
	collide::rq_result R;
	if (Level().ObjectSpace.RayPick(origin, dir, m_range, collide::rqtBoth, R, &m_actor) && R.O)
	{
		CGameObject* object = R.O->cast_game_object();
		if (object && object->cast_physics_shell_holder())
		{
			point.mad(origin, dir, R.range);

			IKinematics* K = PKinematics(R.O->Visual());
			if (K && R.element >= 0 && R.element < K->LL_BoneCount())
			{
				bone = u16(R.element);
				Fmatrix world;
				world.mul_43(R.O->XFORM(), K->LL_GetTransform(bone));
				Fmatrix inverted;
				inverted.invert(world);
				inverted.transform_tiny(bone_pos, point);
			}

			// a living creature is taken at once, a corpse or a thing only if nobody else is near
			CEntityAlive* entity = object->cast_entity_alive();
			if (entity && entity->g_Alive())
				return R.O;
			aimed = R.O;
		}
	}

	// a stomp never reaches the ones standing around, only what is under the feet
	if (m_technique == eStomp)
		return aimed;

	// the closest creature in front of the actor, so that dogs and rats are not missed
	Fvector forward = { dir.x, 0.f, dir.z };
	if (forward.magnitude() < 0.35f)
		return aimed;
	forward.normalize();

	m_nearest.clear();
	Level().ObjectSpace.GetNearest(m_nearest, origin, m_range + 2.f, &m_actor);

	CObject*	best = nullptr;
	float		best_distance = flt_max;

	for (CObject* object : m_nearest)
	{
		if (!object || object->getDestroy())
			continue;

		CGameObject* game_object = object->cast_game_object();
		CEntityAlive* entity = game_object ? game_object->cast_entity_alive() : nullptr;
		if (!entity || !entity->g_Alive())
			continue;

		Fvector center;
		object->Center(center);

		Fvector to;
		to.sub(center, origin);
		if (to.y < -2.f || to.y > 0.7f)
			continue;

		Fvector flat = { to.x, 0.f, to.z };
		const float length = flat.magnitude();
		const float distance = length - _min(object->Radius() * 0.5f, 0.6f);
		if (distance > m_range || distance >= best_distance)
			continue;

		if (length > 0.3f && flat.div(length).dotproduct(forward) < m_cone_cos)
			continue;

		// not through walls
		Fvector ray = to;
		const float ray_length = ray.magnitude();
		if (ray_length > 0.1f)
		{
			ray.div(ray_length);
			collide::rq_result wall;
			if (Level().ObjectSpace.RayPick(origin, ray, ray_length, collide::rqtStatic, wall, &m_actor))
				continue;
		}

		best			= object;
		best_distance	= distance;
		point			= center;
	}

	if (!best)
		return aimed;

	bone = BI_NONE;
	bone_pos.set(0.f, 0.f, 0.f);
	{
		if (IKinematics* K = PKinematics(best->Visual()))
		{
			bone = K->LL_BoneID(TECHNIQUES[m_technique].hit_bone);
			if (bone == BI_NONE)
				bone = K->LL_BoneID("bip01_spine");
			if (bone == BI_NONE)
				bone = K->LL_GetBoneRoot();
		}
	}

	return best;
}

void CActorKick::HitTarget(CObject& target, const Fvector& dir, u16 bone, const Fvector& bone_pos)
{
	CGameObject* object = target.cast_game_object();
	if (!object)
		return;

	CEntityAlive*	entity		= object->cast_entity_alive();
	const bool		alive		= entity && entity->g_Alive();
	CCustomMonster*	monster		= object->cast_custom_monster();
	const bool		protected_	= object->cast_trader() || (monster && monster->invulnerable());

	// the kick throws along the view, but always a bit upwards
	Fvector launch = dir;
	// the heel of the spinning kick goes from the left to the right
	if (m_technique == eUshiro)
		launch.mad(Fvector().set(dir.z, 0.f, -dir.x), 0.5f);
	launch.y = _max(launch.y + 0.1f, m_launch_min_up + 0.15f * m_charge);
	launch.normalize();
	// the stomp pins down instead of throwing
	const bool stomp = (m_technique == eStomp);
	if (stomp)
		launch.set(0.f, -1.f, 0.f);

	// the longer the key was held, the further the body flies
	const float speed = Mix(m_launch_speed, m_charge_launch_speed, m_charge);

	if (entity && !protected_)
	{
		// has to be in the list before the hit is processed
		if (!IsVictim(object->ID()))
		{
			SVictim victim;
			victim.id			= object->ID();
			victim.age			= 0.f;
			victim.launch_age	= -1.f;
			victim.velocity.mul(launch, alive ? speed : speed * 0.7f);
			victim.force_kill	= alive;
			victim.launch		= !stomp;
			m_victims.push_back(victim);
		}
	}

	NET_Packet P;
	SHit hit;
	hit.GenHeader(GE_HIT, object->ID());
	hit.whoID				= m_actor.ID();
	hit.weaponID			= m_actor.ID();
	hit.dir					= launch;
	hit.power				= protected_ ? 0.f : (entity ? m_kill_power : m_object_power);
	hit.boneID				= (bone == BI_NONE) ? 0 : bone;
	hit.p_in_bone_space		= bone_pos;
	hit.impulse				= (entity ? m_hit_impulse : m_object_impulse) * (1.f + 1.5f * m_charge);
	hit.hit_type			= ALife::eHitTypeStrike;
	hit.armor_piercing		= 0.f;
	hit.aim_bullet			= false;
	hit.Write_Packet(P);
	m_actor.u_EventSend(P);
}

void CActorKick::UpdateVictims()
{
	for (auto it = m_victims.begin(); it != m_victims.end();)
	{
		SVictim& victim = *it;
		victim.age += Device.fTimeDelta;

		CObject*		object	= Level().Objects.net_Find(victim.id);
		CGameObject*	game	= object ? object->cast_game_object() : nullptr;
		CEntityAlive*	entity	= game ? game->cast_entity_alive() : nullptr;

		if (!entity || victim.age > 2.f)
		{
			it = m_victims.erase(it);
			continue;
		}

		if (entity->g_Alive())
		{
			// the hit is processed by now, finish those whose immunity saved them
			if (victim.force_kill && victim.age > 0.1f && OnServer())
			{
				victim.force_kill = false;
				entity->KillEntity(m_actor.ID());
			}
			++it;
			continue;
		}

		CPhysicsShell* shell = entity->PPhysicsShell();
		if (shell && shell->isActive())
		{
			if (victim.launch_age < 0.f)
				victim.launch_age = victim.age;

			if (!victim.launch)
			{
				it = m_victims.erase(it);
				continue;
			}

			// keep the speed for a moment, so that the ragdoll surely takes off
			shell->Enable();
			shell->set_LinearVel(victim.velocity);

			if (victim.age - victim.launch_age > 0.08f)
			{
				it = m_victims.erase(it);
				continue;
			}
		}
		++it;
	}
}

void CActorKick::ApplyPose(IKinematics& K) const
{
	if (!IsActive())
		return;

	// while charging the knee is up in the first pose
	SPose key = SamplePose(m_technique, m_state == eStriking ? m_time : 0.f);
	key.weight = Weight();
	if (key.weight <= 0.f)
		return;

	const u16 thigh		= K.LL_BoneID("bip01_r_thigh");
	const u16 calf		= K.LL_BoneID("bip01_r_calf");
	const u16 foot		= K.LL_BoneID("bip01_r_foot");
	const u16 toe		= K.LL_BoneID("bip01_r_toe0");
	const u16 pelvis	= K.LL_BoneID("bip01_pelvis");
	const u16 spine		= K.LL_BoneID("bip01_spine");

	if (thigh == BI_NONE || calf == BI_NONE || foot == BI_NONE || !K.LL_GetBoneVisible(thigh))
		return;

	// the leg goes where the actor looks, in the space of the model
	Fvector view = m_actor.cam_Active()->Direction();
	if (m_actor.active_cam() == eacFreeLook)
		view = m_actor.XFORM().k;

	Fmatrix to_model;
	to_model.invert(m_actor.XFORM());
	to_model.transform_dir(view);

	float heading = atan2(view.x, view.z);
	clamp(heading, -1.4f, 1.4f);

	Fvector right, up, forward;
	forward.set(_sin(heading), 0.f, _cos(heading));
	right.set(_cos(heading), 0.f, -_sin(heading));
	up.set(0.f, 1.f, 0.f);

	// the hips and the support leg turn
	if (!fis_zero(key.turn) && pelvis != BI_NONE)
	{
		const Fvector pivot = K.LL_GetBoneInstance(pelvis).mTransform.c;
		TurnBody(K, pivot, deg2rad(key.turn));
	}

	// the torso leans away from the kick
	if (spine != BI_NONE && K.LL_GetBoneVisible(spine))
	{
		Fvector tilted = up;
		tilted.mad(forward, -tanf(deg2rad(key.lean_back)) * key.weight);
		tilted.mad(right, tanf(deg2rad(key.lean_side)) * key.weight);
		tilted.normalize();
		const Fvector pivot = K.LL_GetBoneInstance(spine).mTransform.c;
		RotateSubtree(K, spine, pivot, up, tilted);
	}

	// raise or lower the leg towards the height of the target
	const float aim_pitch = m_aim_pitch * key.aim;
	const auto to_view = [&](const Fvector& v) -> Fvector
	{
		const float y = v.y * _cos(aim_pitch) + v.z * _sin(aim_pitch);
		const float z = -v.y * _sin(aim_pitch) + v.z * _cos(aim_pitch);

		Fvector result;
		result.mul(right, v.x);
		result.mad(up, y);
		result.mad(forward, z);
		result.normalize();
		return result;
	};

	AimBone(K, thigh, calf, to_view(key.thigh), key.weight);
	AimBone(K, calf, foot, to_view(key.shin), key.weight);
	if (toe != BI_NONE)
		AimBone(K, foot, toe, to_view(key.foot), key.weight);
}

void CActorKick::HideLegs(IKinematics& K) const
{
	const u16 left	= K.LL_BoneID("bip01_l_thigh");
	const u16 right	= K.LL_BoneID("bip01_r_thigh");
	if (Weight() <= 0.f || left == BI_NONE || right == BI_NONE)
		return;

	const Fvector left_hip	= K.LL_GetBoneInstance(left).mTransform.c;
	const Fvector right_hip	= K.LL_GetBoneInstance(right).mTransform.c;
	for (u16 i = 0; i < K.LL_BoneCount(); ++i)
	{
		if (IsInSubtree(K, i, left))
			FoldBones(K, i, left_hip);
		else if (IsInSubtree(K, i, right))
			FoldBones(K, i, right_hip);
	}
}

Fmatrix CActorKick::LegsTransform() const
{
	Fmatrix result = m_actor.XFORM();

	const float weight = Weight();
	if (weight > 0.f)
	{
		// The first person body is kept behind the camera by moving its root back.
		// The legs come out from there, the rest of the body stays.
		if (g_player_hud && g_player_hud->m_legs_model)
			result.c.mad(m_actor.XFORM().k, -m_actor.m_fLegs_shift * weight);

		Fvector forward = m_actor.cam_Active()->Direction();
		forward.y = 0.f;
		if (forward.magnitude() > 0.001f)
			result.c.mad(forward.normalize(), m_view_forward * weight);
		result.c.y += (m_view_up - TECHNIQUES[m_technique].drop) * weight;
	}

	return result;
}

void CActorKick::PoseActorVisual()
{
	if (!IsActive())
		return;

	if (IKinematics* K = PKinematics(m_actor.Visual()))
	{
		// this is called several times per frame, the pose must not pile up
		K->CalculateBones_Invalidate();
		K->CalculateBones(TRUE);
		ApplyPose(*K);
	}
}

void CActorKick::ReleaseLegs()
{
	if (!m_legs)
		return;

	for (u16 i = 0; i < m_legs->LL_BoneCount(); ++i)
		m_legs->LL_GetBoneInstance(i).reset_callback();

	IRenderVisual* visual = m_legs->dcast_RenderVisual();
	::Render->model_Delete(visual);
	m_legs		= nullptr;
	m_legs_name	= nullptr;
}

void CActorKick::RenderKickingLegs(const shared_str& legs_visual)
{
	if (!IsActive())
		return;

	IKinematics* actor_model = PKinematics(m_actor.Visual());
	if (!actor_model)
		return;

	// the model of the first person legs or, without it, the one the actor wears;
	// only the legs are left of it
	const shared_str& visual_name = legs_visual.size() ? legs_visual : m_actor.cNameVisual();
	if (m_legs && m_legs_name != visual_name)
		ReleaseLegs();

	if (!m_legs)
	{
		m_legs_name = visual_name;
		IRenderVisual* visual = ::Render->model_Create(m_legs_name.c_str());
		m_legs = PKinematics(visual);
		if (!m_legs)
		{
			::Render->model_Delete(visual);
			return;
		}

		// its bones are filled in here, not by animations
		for (u16 i = 0; i < m_legs->LL_BoneCount(); ++i)
			m_legs->LL_GetBoneInstance(i).set_callback(bctCustom, nullptr, nullptr, TRUE);
	}

	const u16 bone_count = m_legs->LL_BoneCount();
	const u16 left = m_legs->LL_BoneID("bip01_l_thigh");
	const u16 right = m_legs->LL_BoneID("bip01_r_thigh");
	if (left == BI_NONE || right == BI_NONE)
		return;

	// take the bones without the kick pose, it is applied to the copy
	actor_model->CalculateBones_Invalidate();
	actor_model->CalculateBones(TRUE);

	for (auto& [name, id] : *m_legs->LL_Bones())
	{
		const u16 source = actor_model->LL_BoneID(name);
		if (source != BI_NONE)
			m_legs->LL_GetBoneInstance(id).mTransform.set(actor_model->LL_GetBoneInstance(source).mTransform);
	}

	ApplyPose(*m_legs);

	// everything but the legs shrinks into the point between the hip joints
	Fvector hips;
	hips.average(m_legs->LL_GetBoneInstance(left).mTransform.c, m_legs->LL_GetBoneInstance(right).mTransform.c);
	for (u16 i = 0; i < bone_count; ++i)
	{
		if (!IsInSubtree(*m_legs, i, left) && !IsInSubtree(*m_legs, i, right))
			FoldBones(*m_legs, i, hips);
	}

	// recalculates render transforms and bounds
	m_legs->CalculateBones_Invalidate();
	m_legs->CalculateBones(TRUE);

	Fmatrix transform = LegsTransform();
	const BOOL hud = ::Render->get_HUD();
	::Render->set_HUD(FALSE);
	::Render->set_Transform(&transform);
	::Render->add_Visual(m_legs->dcast_RenderVisual());
	::Render->set_HUD(hud);
}
