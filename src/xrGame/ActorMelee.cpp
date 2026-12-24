#include "StdAfx.h"
#include "ActorMelee.h"

#include "Actor.h"
#include "ActorCondition.h"
#include "ActorEffector.h"
#include "ActorKick.h"
#include "BonePose.h"
#include "CustomMonster.h"
#include "CustomDevice.h"
#include "Entity.h"
#include "entity_alive.h"
#include "Hit.h"
#include "HudAnimatorManager.h"
#include "Inventory.h"
#include "Level.h"
#include "player_hud.h"
#include "CharacterPhysicsSupport.h"
#include "PHMovementControl.h"
#include "PhysicsShellHolder.h"
#include "Weapon.h"
#include "ai/stalker/ai_stalker.h"
#include "../Include/xrRender/Kinematics.h"
#include "../Include/xrRender/RenderVisual.h"
#include "../xrEngine/bone.h"
#include "../xrEngine/CameraBase.h"
#include "../xrEngine/Effector.h"
#include "../xrEngine/XR_IOConsole.h"
#include "../xrEngine/xr_level_controller.h"

using namespace BonePose;

namespace
{
	const ECamEffectorType	MELEE_CAM_EFFECTOR	= (ECamEffectorType)0x4D45;
	const float				LOWERED_DROP		= 0.25f;
	const float				GRAB_TIME			= 0.28f;
	const float				GRAB_LENGTH			= 0.75f;

	typedef CActorMelee::SArm SArm;

	//									wrist						fingers						palm						shoulder					elbow					curl
	const SArm GUARD	= { { 0.115f,-0.110f, 0.38f}, {-0.25f, 0.75f, 0.60f}, {-1.0f, 0.00f, 0.15f}, {0.18f,-0.17f, 0.00f}, {0.6f,-1.0f, 0.0f}, 1.0f };
	const SArm JAB_BACK	= { { 0.150f,-0.120f, 0.30f}, {-0.15f, 0.50f, 0.85f}, {-0.8f,-0.50f, 0.00f}, {0.19f,-0.16f,-0.02f}, {0.8f,-1.0f, 0.0f}, 1.0f };
	const SArm JAB_HIT	= { { 0.025f,-0.075f, 0.56f}, {-0.08f, 0.08f, 1.00f}, { 0.0f,-1.00f, 0.00f}, {0.15f,-0.15f, 0.10f}, {1.0f,-0.8f, 0.0f}, 1.0f };
	const SArm HOOK_BACK= { { 0.250f,-0.090f, 0.34f}, {-0.45f, 0.20f, 0.90f}, {-0.3f,-1.00f, 0.00f}, {0.19f,-0.15f,-0.01f}, {1.0f,-0.2f,-0.2f}, 1.0f };
	const SArm HOOK_HIT	= { { 0.045f,-0.085f, 0.47f}, {-1.00f, 0.05f, 0.35f}, { 0.0f,-1.00f, 0.00f}, {0.17f,-0.16f, 0.06f}, {1.0f,-0.25f,0.2f}, 1.0f };
	const SArm HOOK_END	= { {-0.090f,-0.110f, 0.40f}, {-1.00f, 0.00f,-0.10f}, { 0.0f,-1.00f, 0.00f}, {0.13f,-0.17f, 0.08f}, {0.7f,-0.4f, 0.6f}, 1.0f };
	const SArm UPP_BACK	= { { 0.140f,-0.250f, 0.31f}, {-0.10f, 0.45f, 0.90f}, {-0.6f, 0.60f,-0.40f}, {0.18f,-0.22f,-0.01f}, {0.6f,-1.0f,-0.3f}, 1.0f };
	const SArm UPP_HIT	= { { 0.040f,-0.095f, 0.42f}, {-0.12f, 0.90f, 0.40f}, { 0.0f,-0.30f,-1.00f}, {0.15f,-0.16f, 0.07f}, {0.35f,-1.0f,0.1f}, 1.0f };
	const SArm UPP_END	= { { 0.025f,-0.025f, 0.40f}, {-0.10f, 1.00f, 0.00f}, { 0.0f, 0.00f,-1.00f}, {0.15f,-0.13f, 0.07f}, {0.35f,-1.0f,0.2f}, 1.0f };
	const SArm BLOCK	= { { 0.080f,-0.095f, 0.33f}, {-0.30f, 1.00f, 0.00f}, {-0.2f, 0.00f,-1.00f}, {0.16f,-0.18f, 0.03f}, {0.1f,-1.0f, 0.15f}, 1.0f };
	const SArm REACH	= { { 0.100f,-0.100f, 0.48f}, {-0.25f, 0.20f, 1.00f}, {-1.0f,-0.20f, 0.00f}, {0.16f,-0.15f, 0.08f}, {0.6f,-1.0f, 0.0f}, 0.05f };
	const SArm CLUTCH	= { { 0.050f,-0.095f, 0.50f}, {-0.45f, 0.20f, 0.90f}, {-1.0f,-0.20f, 0.00f}, {0.15f,-0.15f, 0.09f}, {0.6f,-1.0f, 0.0f}, 1.0f };
	const SArm YANK		= { { 0.100f,-0.170f, 0.28f}, {-0.45f, 0.45f, 0.75f}, {-1.0f, 0.00f, 0.00f}, {0.18f,-0.19f,-0.03f}, {0.8f,-1.0f,-0.3f}, 1.0f };

	struct SPunchKey
	{
		float		time;
		const SArm*	pose;
		bool		snap;	// accelerates into the pose
	};

	// the first key is the pose at the moment of the strike
	const SPunchKey STRAIGHT_KEYS[]	= { {0.09f, &JAB_HIT, true}, {0.16f, &JAB_HIT, false}, {0.38f, &GUARD, false} };
	const SPunchKey HOOK_KEYS[]		= { {0.05f, &HOOK_BACK, false}, {0.14f, &HOOK_HIT, true}, {0.21f, &HOOK_END, false}, {0.45f, &GUARD, false} };
	const SPunchKey UPPER_KEYS[]		= { {0.06f, &UPP_BACK, false}, {0.15f, &UPP_HIT, true}, {0.22f, &UPP_END, false}, {0.48f, &GUARD, false} };

	struct SPunch
	{
		const SArm*	wind;	// while charging
		const SPunchKey*	keys;
		u32			count;
		float		hit;
	};
	const SPunch PUNCHES[] =
	{
		{ &JAB_BACK,	STRAIGHT_KEYS,	3, 0.09f },
		{ &HOOK_BACK,	HOOK_KEYS,		4, 0.13f },
		{ &UPP_BACK,	UPPER_KEYS,		4, 0.14f },
	};

	float EaseInOut(float t)
	{
		clamp(t, 0.f, 1.f);
		return t * t * (3.f - 2.f * t);
	}

	SArm MixArm(const SArm& a, const SArm& b, float t)
	{
		SArm r;
		r.wrist.lerp(a.wrist, b.wrist, t);
		r.fingers.lerp(a.fingers, b.fingers, t);
		r.palm.lerp(a.palm, b.palm, t);
		r.shoulder.lerp(a.shoulder, b.shoulder, t);
		r.elbow.lerp(a.elbow, b.elbow, t);
		r.curl = a.curl + (b.curl - a.curl) * t;
		return r;
	}

	void ApproachArm(SArm& pose, const SArm& target, float rate, float dt)
	{
		pose = MixArm(pose, target, 1.f - exp(-rate * dt));
	}

	float ApproachLinear(float value, float target, float step)
	{
		if (value < target)
			return _min(value + step, target);
		return _max(value - step, target);
	}

	// ---- skeleton posing ----

	struct SBasis
	{
		Fvector x, y, z;

		// direction - first axis, up - the second one as close as possible
		void Build(const Fvector& direction, const Fvector& up)
		{
			x.normalize_safe(direction);
			y.mad(up, x, -up.dotproduct(x));
			if (y.magnitude() < 0.001f)
				y.set(-x.y, x.x, 0.f);
			y.normalize_safe();
			z.crossproduct(x, y);
		}
	};

	// rotation which turns one basis into another
	struct SRotate
	{
		SBasis from, to;

		void Apply(Fvector& result, const Fvector& v) const
		{
			const float a = v.dotproduct(from.x);
			const float b = v.dotproduct(from.y);
			const float c = v.dotproduct(from.z);
			result.mul(to.x, a);
			result.mad(to.y, b);
			result.mad(to.z, c);
		}
		Fvector operator()(const Fvector& v) const
		{
			Fvector result;
			Apply(result, v);
			return result;
		}
	};

	SRotate RotationBetween(const Fvector& direction0, const Fvector& up0, const Fvector& direction1, const Fvector& up1)
	{
		SRotate r;
		r.from.Build(direction0, up0);
		r.to.Build(direction1, up1);
		return r;
	}

	// moves the bone with the rotation around pivot0 which goes to pivot1
	Fmatrix PlaceBone(const Fmatrix& bind, const SRotate& R, const Fvector& pivot0, const Fvector& pivot1)
	{
		Fmatrix M;
		M.identity();
		R.Apply(M.i, bind.i);
		R.Apply(M.j, bind.j);
		R.Apply(M.k, bind.k);
		Fvector offset;
		offset.sub(bind.c, pivot0);
		M.c.add(R(offset), pivot1);
		return M;
	}

	Fvector DirectionTo(const Fvector& from, const Fvector& to)
	{
		Fvector d;
		d.sub(to, from);
		d.normalize_safe();
		return d;
	}

	// elbow position of the two bone chain, the wrist is moved into reach
	Fvector SolveElbow(const Fvector& shoulder, Fvector& wrist, const Fvector& elbow_dir, float upper, float lower)
	{
		Fvector D;
		D.sub(wrist, shoulder);
		float d = D.magnitude();
		D.normalize_safe();
		d = _max(_min(d, upper + lower - 0.002f), _abs(upper - lower) + 0.01f);
		wrist.mad(shoulder, D, d);

		Fvector pole;
		pole.mad(elbow_dir, D, -elbow_dir.dotproduct(D));
		if (pole.magnitude() < 0.001f)
			pole.set(0.f, -1.f, 0.f);
		pole.normalize_safe();

		const float x = (upper * upper - lower * lower + d * d) / (2.f * d);
		const float h = _sqrt(_max(upper * upper - x * x, 0.f));

		Fvector elbow;
		elbow.mad(shoulder, D, x);
		elbow.mad(pole, h);
		return elbow;
	}

	struct SHandsRig
	{
		IKinematics&			K;
		xr_vector<Fmatrix>		bind;
		xr_vector<Fmatrix>		pose;
		xr_vector<u8>			posed;

		explicit SHandsRig(IKinematics& model) : K(model)
		{
			const u16 count = K.LL_BoneCount();
			bind.resize(count);
			pose.resize(count);
			posed.assign(count, 0);
			for (u16 i = 0; i < count; ++i)
				bind[i].invert(K.LL_GetData(i).m2b_transform);
		}

		u16 Bone(LPCSTR name) const { return K.LL_BoneID(name); }
		u16 SideBone(int side, LPCSTR prefix, LPCSTR suffix) const
		{
			string64 name;
			xr_strconcat(name, prefix, side ? "r" : "l", suffix);
			return Bone(name);
		}

		void Set(u16 bone, const Fmatrix& M)
		{
			pose[bone] = M;
			posed[bone] = 1;
		}

		// bones which are not posed follow their parents
		void Spread(u16 bone, u16 parent)
		{
			if (!posed[bone])
			{
				if (parent == BI_NONE)
					pose[bone] = bind[bone];
				else
				{
					Fmatrix inverted, local;
					inverted.invert(bind[parent]);
					local.mul_43(inverted, bind[bone]);
					pose[bone].mul_43(pose[parent], local);
				}
			}
			for (CBoneData* child : K.LL_GetData(bone).children)
				Spread(child->GetSelfID(), bone);
		}

		// fingers of the hand, hand - transform of the bind hand into the posed one
		void Fingers(int side, const Fmatrix& hand, const Fvector& forward, const Fvector& palm, const Fvector& thumb_side, float curl)
		{
			Fvector side_axis;
			side_axis.crossproduct(forward, palm);

			for (int finger = 1; finger <= 4; ++finger)
			{
				string64 name;
				u16 bones[3];
				for (int j = 0; j < 3; ++j)
				{
					xr_sprintf(name, "bip01_%s_finger%d%s", side ? "r" : "l", finger, j == 0 ? "" : (j == 1 ? "1" : "2"));
					bones[j] = Bone(name);
				}
				if (bones[0] == BI_NONE || bones[1] == BI_NONE || bones[2] == BI_NONE)
					continue;

				const float open[3] = { 5.f, 15.f, 25.f };
				const float closed[3] = { 80.f, 175.f, 245.f };

				Fvector position = bind[bones[0]].c;
				Fvector direction = forward;
				float length = 0.02f;
				for (int j = 0; j < 3; ++j)
				{
					if (j < 2)
					{
						Fvector segment;
						segment.sub(bind[bones[j + 1]].c, bind[bones[j]].c);
						length = segment.magnitude();
						direction.normalize_safe(segment);
					}

					const float angle = deg2rad(open[j] + (closed[j] - open[j]) * curl);
					Fvector wanted;
					wanted.mul(forward, _cos(angle));
					wanted.mad(palm, _sin(angle));

					const SRotate R = RotationBetween(direction, side_axis, wanted, side_axis);
					Fmatrix M;
					M.mul_43(hand, PlaceBone(bind[bones[j]], R, bind[bones[j]].c, position));
					Set(bones[j], M);
					position.mad(wanted, length);
				}
			}

			// the thumb, directions are along the fingers, the palm and to the thumb side
			const u16 bones[3] = { SideBone(side, "", "_finger0"), SideBone(side, "", "_finger01"), SideBone(side, "", "_finger02") };
			if (bones[0] == BI_NONE || bones[1] == BI_NONE || bones[2] == BI_NONE)
				return;

			const Fvector open[3] = { {0.70f, 0.15f, 0.70f}, {0.85f, 0.10f, 0.50f}, {0.95f, 0.10f, 0.30f} };
			const Fvector closed[3] = { {0.75f, 0.45f, 0.40f}, {0.55f, 0.80f,-0.25f}, {0.15f, 0.75f,-0.65f} };

			Fvector position = bind[bones[0]].c;
			Fvector direction = forward;
			float length = 0.02f;
			for (int j = 0; j < 3; ++j)
			{
				if (j < 2)
				{
					Fvector segment;
					segment.sub(bind[bones[j + 1]].c, bind[bones[j]].c);
					length = segment.magnitude();
					direction.normalize_safe(segment);
				}

				Fvector local;
				local.lerp(open[j], closed[j], curl);
				Fvector wanted;
				wanted.mul(forward, local.x);
				wanted.mad(palm, local.y);
				wanted.mad(thumb_side, local.z);
				wanted.normalize_safe();

				const SRotate R = RotationBetween(direction, palm, wanted, palm);
				Fmatrix M;
				M.mul_43(hand, PlaceBone(bind[bones[j]], R, bind[bones[j]].c, position));
				Set(bones[j], M);
				position.mad(wanted, length);
			}
		}

		void Arm(int side, const SArm& arm)
		{
			const u16 clavicle	= SideBone(side, "", "_clavicle");
			const u16 upperarm	= SideBone(side, "", "_upperarm");
			const u16 forearm	= SideBone(side, "", "_forearm");
			const u16 twist		= SideBone(side, "", "_forearm_twist");
			const u16 hand		= SideBone(side, "", "_hand");
			if (upperarm == BI_NONE || forearm == BI_NONE || hand == BI_NONE)
				return;

			const Fvector S0 = bind[upperarm].c;
			const Fvector E0 = bind[forearm].c;
			const Fvector W0 = bind[hand].c;

			const Fvector S = arm.shoulder;
			Fvector W = arm.wrist;
			const Fvector E = SolveElbow(S, W, arm.elbow, E0.distance_to(S0), W0.distance_to(E0));

			Fvector upper0, lower0, upper1, lower1, normal0, normal1;
			upper0.sub(E0, S0);
			lower0.sub(W0, E0);
			upper1.sub(E, S);
			lower1.sub(W, E);
			normal0.crossproduct(upper0, lower0);
			normal1.crossproduct(upper1, lower1);
			if (normal1.magnitude() < 0.00001f)
				normal1.crossproduct(arm.elbow, upper1);

			const SRotate Ru = RotationBetween(upper0, normal0, upper1, normal1);
			const SRotate Rf = RotationBetween(lower0, normal0, lower1, normal1);

			// the frame of the hand in the bind pose: along the fingers, to the palm, to the thumb
			Fvector forward, thumb_side, palm;
			{
				Fvector mean = { 0.f, 0.f, 0.f };
				int found = 0;
				u16 index = BI_NONE, little = BI_NONE;
				for (int finger = 1; finger <= 4; ++finger)
				{
					string64 name;
					xr_sprintf(name, "bip01_%s_finger%d", side ? "r" : "l", finger);
					const u16 id = Bone(name);
					if (id == BI_NONE)
						continue;
					mean.add(bind[id].c);
					++found;
					if (finger == 1)
						index = id;
					if (finger == 4)
						little = id;
				}
				if (found == 0 || index == BI_NONE || little == BI_NONE)
					return;
				mean.div(float(found));
				forward = DirectionTo(W0, mean);
				thumb_side.sub(bind[index].c, bind[little].c);
				thumb_side.mad(forward, -thumb_side.dotproduct(forward));
				thumb_side.normalize_safe();
				palm.crossproduct(thumb_side, forward);
				palm.mul(side ? -1.f : 1.f);
				palm.normalize_safe();
			}

			const SRotate Rh = RotationBetween(forward, palm, arm.fingers, arm.palm);

			SRotate identity;
			identity.from.x.set(1, 0, 0);	identity.from.y.set(0, 1, 0);	identity.from.z.set(0, 0, 1);
			identity.to = identity.from;

			if (clavicle != BI_NONE)
				Set(clavicle, PlaceBone(bind[clavicle], identity, S0, S));
			Set(upperarm, PlaceBone(bind[upperarm], Ru, S0, S));
			Set(forearm, PlaceBone(bind[forearm], Rf, E0, E));

			if (twist != BI_NONE)
			{
				// the twist bone takes a part of the hand roll
				const Fvector axis = DirectionTo(E, W);
				Fvector u = Rf(palm);
				Fvector v = Rh(palm);
				u.mad(axis, -u.dotproduct(axis));
				v.mad(axis, -v.dotproduct(axis));
				Fvector cross;
				cross.crossproduct(u, v);
				const float angle = atan2(cross.dotproduct(axis), u.dotproduct(v)) * 0.6f;

				Fmatrix roll;
				roll.rotation(axis, angle);

				Fvector offset;
				offset.sub(bind[twist].c, E0);
				const Fvector position = Fvector().add(E, Rf(offset));

				SRotate R = Rf;
				roll.transform_dir(R.to.x);
				roll.transform_dir(R.to.y);
				roll.transform_dir(R.to.z);
				Set(twist, PlaceBone(bind[twist], R, bind[twist].c, position));
			}

			// the hand turns around the wrist
			Fmatrix T;
			T.identity();
			Rh.Apply(T.i, Fvector().set(1, 0, 0));
			Rh.Apply(T.j, Fvector().set(0, 1, 0));
			Rh.Apply(T.k, Fvector().set(0, 0, 1));
			T.c.sub(W, Rh(W0));

			Fmatrix M;
			M.mul_43(T, bind[hand]);
			Set(hand, M);

			Fingers(side, T, forward, palm, thumb_side, arm.curl);
		}

		void Apply()
		{
			const u16 root = K.LL_GetBoneRoot();
			Spread(root, BI_NONE);
			for (u16 i = 0; i < K.LL_BoneCount(); ++i)
				K.LL_GetBoneInstance(i).mTransform.set(pose[i]);
			K.CalculateBones_Invalidate();
			K.CalculateBones(TRUE);
		}
	};

	class CMeleeCameraEffector : public CEffectorCam
	{
		CActorMelee&	m_melee;
		float			m_fov_added;

	public:
		CMeleeCameraEffector(CActorMelee& melee) :
			CEffectorCam(MELEE_CAM_EFFECTOR, 1000000.f), m_melee(melee), m_fov_added(0.f) {}

		virtual BOOL ProcessCam(SCamEffectorInfo& info) override
		{
			float pitch, yaw, roll, fov;
			m_melee.CameraOffset(pitch, yaw, roll, fov);

			// finished
			if (!m_melee.MovesCamera() && _abs(m_fov_added) < 0.05f)
				return FALSE;

			// turns the pair of orthogonal vectors, a goes towards b
			const auto turn = [](Fvector& v0, Fvector& v1, float angle)
			{
				const Fvector old0 = v0;
				const Fvector old1 = v1;
				v0.mul(old0, _cos(angle)).mad(old1, _sin(angle));
				v1.mul(old1, _cos(angle)).mad(old0, -_sin(angle));
			};

			Fvector right;
			right.crossproduct(info.n, info.d).normalize();
			turn(info.d, info.n, deg2rad(pitch));
			right.crossproduct(info.n, info.d).normalize();
			turn(info.n, right, deg2rad(roll));

			Fmatrix M;
			M.rotateY(deg2rad(yaw));
			M.transform_dir(info.d);
			M.transform_dir(info.n);
			info.r.crossproduct(info.n, info.d).normalize();

			float blend = 10.f * Device.fTimeDelta;
			clamp(blend, 0.f, 1.f);
			info.fFov += fov - m_fov_added * (1.f - blend);
			m_fov_added = fov;
			return TRUE;
		}
	};
}

CActorMelee::CActorMelee(CActor& actor) :
	m_actor(actor),
	m_model(nullptr)
{
	Load();
	Reset();
}

CActorMelee::~CActorMelee()
{
	ReleaseHands();
	m_swing_sound.destroy();
	for (ref_sound& sound : m_hit_sounds)
		sound.destroy();
}

void CActorMelee::Load()
{
	const auto read = [](LPCSTR line, float def) -> float
	{
		return READ_IF_EXISTS(pGameGlobals, r_float, "actor_melee", line, def);
	};

	m_range				= read("range", 1.5f);
	m_cone_cos			= _cos(deg2rad(read("cone_angle", 30.f)));
	m_charge_time		= _max(read("charge_time", 2.0f), 0.3f);
	m_speed				= _max(read("speed", 1.f), 0.1f);
	m_damage			= read("damage", 0.07f);
	m_charge_damage		= read("charge_damage", 0.13f);
	m_head_damage		= read("head_damage_scale", 1.3f);
	m_knockout_health	= read("knockout_health", 0.15f);
	m_stun_time			= read("stun_time", 0.7f);
	m_charge_stun_time	= read("charge_stun_time", 1.3f);
	m_monster_power		= read("monster_power", 0.25f);
	m_object_impulse	= read("object_impulse", 60.f);
	m_punch_power_cost	= read("punch_power_cost", 0.006f);
	m_grab_range		= read("grab_range", 1.7f);
	m_grab_stun_time	= read("grab_stun_time", 2.0f);
	m_block_damage		= read("block_damage_scale", 0.15f);
	m_block_power_cost	= read("block_power_cost", 0.03f);
	m_dodge_speed		= read("dodge_speed", 9.f);
	m_dodge_duration	= _max(read("dodge_duration", 0.22f), 0.05f);
	m_dodge_delay		= read("dodge_delay", 0.6f);
	m_dodge_power_cost	= read("dodge_power_cost", 0.04f);
	m_dodge_roll		= read("dodge_camera_roll", 5.f);

	const auto sound = [](ref_sound& S, LPCSTR line, LPCSTR def)
	{
		LPCSTR name = READ_IF_EXISTS(pGameGlobals, r_string, "actor_melee", line, def);
		S.create(name, st_Effect, sg_SourceType);
	};
	sound(m_swing_sound,	"snd_swing",	"actor\\kick_swing");
	sound(m_hit_sounds[0],	"snd_hit_1",	"actor\\kick_hit_1");
	sound(m_hit_sounds[1],	"snd_hit_2",	"actor\\kick_hit_2");
	sound(m_hit_sounds[2],	"snd_hit_3",	"actor\\kick_hit_3");
}

void CActorMelee::Reset()
{
	for (SHand& hand : m_hands)
	{
		hand.phase		= ePhaseIdle;
		hand.technique	= eStraight;
		hand.time		= 0.f;
		hand.charge		= 0.f;
		hand.connected	= false;
		hand.pose		= GUARD;
		hand.start		= GUARD;
	}
	m_lowered		= false;
	m_raise			= 0.f;
	m_block_held	= false;
	m_block			= 0.f;
	m_grab_time		= -1.f;
	m_grab_done		= false;
	m_combo			= eStraight;
	m_combo_time	= 0.f;
	m_walk_phase	= 0.f;
	m_sway.set(0, 0, 0);
	m_last_dir.set(0, 0, 1);
	m_taken_item	= u16(-1);
	m_taken_time	= 0.f;
	m_dodge_time	= -1.f;
	m_dodge_cooldown = 0.f;
	m_dodge_dir.set(0, 0, 0);
	m_dodge_side	= 0.f;
	m_jolt_pitch = m_jolt_yaw = m_jolt_roll = m_jolt_fov = 0.f;
}

// nothing in the hands and nothing keeps them busy
bool CActorMelee::FistsAvailable() const
{
	if (!IsGameTypeSingle() || !g_player_hud || !m_actor.g_Alive() || m_actor.Holder() || m_actor.IsTalking())
		return false;
	if (m_actor.GetMovementState(ACTOR_DEFS::eReal) & ACTOR_DEFS::mcClimb)
		return false;

	const CInventory& inventory = m_actor.inventory();
	if (inventory.GetActiveSlot() != NO_ACTIVE_SLOT || inventory.GetNextActiveSlot() != NO_ACTIVE_SLOT)
		return false;

	// a detector or something else in the hands, or a hands animation is playing
	if (g_player_hud->attached_item(0) || g_player_hud->attached_item(1))
		return false;
	return !m_actor.HudAnimator() || !m_actor.HudAnimator()->IsActive();
}

bool CActorMelee::FistsUp() const
{
	return FistsAvailable() && !m_lowered;
}

bool CActorMelee::OnPress(int cmd)
{
	if (!m_actor.g_Alive() || m_actor.Holder())
		return false;

	if (cmd == kDODGE)
	{
		StartDodge();
		return true;
	}

	if (cmd != kWPN_FIRE && cmd != kWPN_ZOOM && cmd != kFISTS && cmd != kBLOCK)
		return false;

	if (!FistsAvailable())
		return false;

	if (cmd == kFISTS)
	{
		m_lowered = !m_lowered;
		if (m_lowered)
		{
			for (SHand& hand : m_hands)
				hand.phase = ePhaseIdle;
			m_grab_time = -1.f;
		}
		return true;
	}

	if (cmd == kBLOCK)
	{
		m_lowered = false;
		m_block_held = true;
		for (SHand& hand : m_hands)
			if (hand.phase == ePhaseCharging)
				hand.phase = ePhaseIdle;
		return true;
	}

	// the first press only raises the lowered fists
	if (m_lowered)
	{
		m_lowered = false;
		return true;
	}

	if (m_grab_time >= 0.f || m_block_held)
		return true;

	const int side = (cmd == kWPN_FIRE) ? 0 : 1;
	const SHand& other = m_hands[1 - side];
	if (other.phase == ePhaseCharging || (other.phase == ePhaseStriking && other.time < 0.06f && !other.connected))
	{
		StartGrab();
		return true;
	}

	StartCharge(side);
	return true;
}

bool CActorMelee::OnRelease(int cmd)
{
	if (cmd == kBLOCK)
	{
		m_block_held = false;
		return true;
	}

	if (cmd != kWPN_FIRE && cmd != kWPN_ZOOM)
		return false;

	const int side = (cmd == kWPN_FIRE) ? 0 : 1;
	if (m_hands[side].phase == ePhaseCharging)
	{
		StartStrike(side);
		return true;
	}
	return false;
}

void CActorMelee::StartCharge(int side)
{
	SHand& hand = m_hands[side];
	if (hand.phase == ePhaseCharging)
		return;
	// the previous punch of this hand goes on for a moment
	if (hand.phase == ePhaseStriking && !hand.connected)
		return;

	if (m_combo_time <= 0.f)
		m_combo = eStraight;
	else
		m_combo = (m_combo + 1 + (::Random.randF() < 0.35f ? 1 : 0)) % eTechniqueCount;

	hand.phase		= ePhaseCharging;
	hand.technique	= ETechnique(m_combo);
	// looking up or down asks for the uppercut
	if (_abs(m_actor.cam_Active()->Direction().y) > 0.6f)
		hand.technique = eUppercut;
	hand.time		= 0.f;
	hand.charge		= 0.f;
	hand.connected	= false;
}

void CActorMelee::StartStrike(int side)
{
	SHand& hand = m_hands[side];
	const float cost = m_punch_power_cost * (1.f + 2.f * hand.charge);
	if (m_actor.conditions().GetPower() < cost)
	{
		hand.phase = ePhaseIdle;
		return;
	}
	m_actor.conditions().ChangePower(-cost);

	hand.phase		= ePhaseStriking;
	hand.time		= 0.f;
	hand.connected	= false;
	hand.start		= hand.pose;
	m_combo_time	= 1.2f;

	Play(m_swing_sound, 1.35f - 0.3f * hand.charge);
}

void CActorMelee::StartGrab()
{
	for (SHand& hand : m_hands)
	{
		hand.phase = ePhaseIdle;
		hand.charge = 0.f;
	}
	m_grab_time = 0.f;
	m_grab_done = false;
	Play(m_swing_sound, 1.15f);
}

void CActorMelee::StartDodge()
{
	if (m_dodge_time >= 0.f || m_dodge_cooldown > 0.f || !IsGameTypeSingle())
		return;

	const u32 state = m_actor.GetMovementState(ACTOR_DEFS::eReal);
	if (state & (ACTOR_DEFS::mcClimb | ACTOR_DEFS::mcJump | ACTOR_DEFS::mcFall))
		return;
	if (m_actor.conditions().GetPower() < m_dodge_power_cost)
		return;

	Fvector forward = m_actor.cam_Active()->Direction();
	if (m_actor.active_cam() == eacFreeLook)
		forward = m_actor.XFORM().k;
	forward.y = 0.f;
	forward.normalize_safe();
	Fvector right;
	right.set(forward.z, 0.f, -forward.x);

	const u32 wish = m_actor.GetMovementState(ACTOR_DEFS::eWishful);
	float ahead = 0.f, side = 0.f;
	if (wish & ACTOR_DEFS::mcFwd)		ahead += 1.f;
	if (wish & ACTOR_DEFS::mcBack)		ahead -= 1.f;
	if (wish & ACTOR_DEFS::mcRStrafe)	side += 1.f;
	if (wish & ACTOR_DEFS::mcLStrafe)	side -= 1.f;
	// standing still - step back
	if (fis_zero(ahead) && fis_zero(side))
		ahead = -1.f;

	m_dodge_dir.mul(forward, ahead);
	m_dodge_dir.mad(right, side);
	m_dodge_dir.normalize_safe();
	m_dodge_side	= side;
	m_dodge_time	= 0.f;
	m_dodge_cooldown = m_dodge_delay;
	m_actor.conditions().ChangePower(-m_dodge_power_cost);

	Play(m_swing_sound, 0.75f);
}

Fvector CActorMelee::DodgeVelocity() const
{
	// fast from the start, slows down at the end
	const float k = m_dodge_time / m_dodge_duration;
	const float speed = m_dodge_speed * (k < 0.6f ? 1.f : 1.f - (k - 0.6f) * 1.75f);
	Fvector v;
	v.mul(m_dodge_dir, _max(speed, 0.f));
	return v;
}

void CActorMelee::Update()
{
	const float dt = Device.fTimeDelta;

	m_dodge_cooldown = _max(m_dodge_cooldown - dt, 0.f);
	if (m_dodge_time >= 0.f)
	{
		m_dodge_time += dt;
		if (m_dodge_time >= m_dodge_duration || !m_actor.g_Alive())
			m_dodge_time = -1.f;
	}

	m_jolt_pitch *= exp(-9.f * dt);
	m_jolt_yaw *= exp(-9.f * dt);
	m_jolt_roll *= exp(-9.f * dt);
	m_jolt_fov *= exp(-9.f * dt);

	UpdateTakenWeapon();

	const bool available = FistsAvailable();
	if (!available)
	{
		// the next time the hands are empty the fists are up again
		if (m_actor.inventory().GetActiveSlot() != NO_ACTIVE_SLOT)
			m_lowered = false;
		for (SHand& hand : m_hands)
		{
			hand.phase = ePhaseIdle;
			hand.pose = GUARD;
		}
		m_grab_time = -1.f;
		m_block_held = false;
		m_block = 0.f;
		m_raise = 0.f;
	}
	else
	{
		m_raise = ApproachLinear(m_raise, m_lowered ? 0.f : 1.f, dt * 4.5f);
		m_block = ApproachLinear(m_block, m_block_held ? 1.f : 0.f, dt * 9.f);
		m_combo_time = _max(m_combo_time - dt, 0.f);

		if (m_grab_time >= 0.f)
			UpdateGrab(dt);
		else
		{
			UpdateHand(0, dt);
			UpdateHand(1, dt);
		}

		// the hands lag behind the view and swing with the steps
		const Fvector dir = m_actor.cam_Active()->Direction();
		Fvector right;
		right.crossproduct(Fvector().set(0, 1, 0), dir).normalize_safe();
		Fvector delta;
		delta.sub(dir, m_last_dir);
		m_last_dir = dir;
		m_sway.x += delta.dotproduct(right) * 0.25f;
		m_sway.y += delta.y * 0.25f;
		clamp(m_sway.x, -0.035f, 0.035f);
		clamp(m_sway.y, -0.035f, 0.035f);
		m_sway.mul(exp(-8.f * dt));

		Fvector velocity = m_actor.character_physics_support()->movement()->GetVelocity();
		velocity.y = 0.f;
		const float speed = _min(velocity.magnitude(), 7.f);
		if (speed > 0.3f && m_actor.character_physics_support()->movement()->Environment() == CPHMovementControl::peOnGround)
			m_walk_phase += dt * (4.f + speed * 1.3f);
	}

	const bool camera = MovesCamera();
	if (camera && m_actor.HasCameraEffector() && !m_actor.Cameras().GetCamEffector(MELEE_CAM_EFFECTOR))
		m_actor.Cameras().AddCamEffector(new CMeleeCameraEffector(*this));
}

void CActorMelee::UpdateHand(int side, float dt)
{
	SHand& hand = m_hands[side];
	const SHand& other = m_hands[1 - side];

	switch (hand.phase)
	{
	case ePhaseCharging:
		{
			hand.time += dt;
			hand.charge = _min(_max(hand.time - 0.2f, 0.f) / m_charge_time, 1.f);
			SArm wind = *PUNCHES[hand.technique].wind;
			// the fist pulls back and trembles with the strength
			wind.wrist.z -= 0.03f * hand.charge;
			wind.wrist.x += 0.004f * hand.charge * _sin(Device.fTimeGlobal * 47.f);
			wind.wrist.y += 0.003f * hand.charge * _sin(Device.fTimeGlobal * 61.f);
			ApproachArm(hand.pose, wind, 12.f, dt);
		}
		break;
	case ePhaseStriking:
		{
			const SPunch& technique = PUNCHES[hand.technique];
			const float previous = hand.time;
			hand.time += dt * m_speed;

			const SArm* from = &hand.start;
			float from_time = 0.f;
			u32 i = 0;
			while (i + 1 < technique.count && hand.time > technique.keys[i].time)
			{
				from = technique.keys[i].pose;
				from_time = technique.keys[i].time;
				++i;
			}
			const SPunchKey& key = technique.keys[i];
			float t = (hand.time - from_time) / (key.time - from_time);
			clamp(t, 0.f, 1.f);
			t = key.snap ? t * t : EaseInOut(t);
			hand.pose = MixArm(*from, *key.pose, t);

			if (!hand.connected && previous < technique.hit && hand.time >= technique.hit)
			{
				hand.connected = true;
				Punch(side);
			}
			if (hand.time >= technique.keys[technique.count - 1].time)
				hand.phase = ePhaseIdle;
		}
		break;
	default:
		{
			SArm guard = GUARD;
			// the free fist covers the face while the other one punches
			if (other.phase == ePhaseStriking)
			{
				guard.wrist.z -= 0.03f;
				guard.wrist.x -= 0.01f;
				guard.wrist.y += 0.01f;
			}
			ApproachArm(hand.pose, guard, 10.f, dt);
		}
		break;
	}
}

void CActorMelee::UpdateGrab(float dt)
{
	m_grab_time += dt;

	SArm target = GUARD;
	float rate = 16.f;
	if (m_grab_time < 0.18f)
		target = REACH;
	else if (m_grab_time < 0.34f)
	{
		target = CLUTCH;
		rate = 22.f;
	}
	else if (m_grab_time < 0.55f)
		target = YANK;
	else
		rate = 9.f;

	for (SHand& hand : m_hands)
		ApproachArm(hand.pose, target, rate, dt);

	if (!m_grab_done && m_grab_time >= GRAB_TIME)
	{
		m_grab_done = true;
		Grab();
	}
	if (m_grab_time >= GRAB_LENGTH)
		m_grab_time = -1.f;
}

// the weapon taken from an enemy goes into the hands
void CActorMelee::UpdateTakenWeapon()
{
	if (m_taken_item == u16(-1))
		return;

	m_taken_time += Device.fTimeDelta;
	if (m_taken_time > 3.f || !m_actor.g_Alive())
	{
		m_taken_item = u16(-1);
		return;
	}
	// after the movement of the hands
	if (m_taken_time < 0.45f)
		return;

	CObject* object = Level().Objects.net_Find(m_taken_item);
	if (!object || object->H_Parent() != &m_actor)
		return;

	CGameObject* game_object = object->cast_game_object();
	CInventoryItem* item = game_object ? game_object->cast_inventory_item() : nullptr;
	m_taken_item = u16(-1);
	if (!item)
		return;

	CInventory& inventory = m_actor.inventory();
	if (inventory.GetActiveSlot() != NO_ACTIVE_SLOT)
		return;

	if (!inventory.InSlot(item))
	{
		const u16 slot = item->BaseSlot();
		if (slot == NO_ACTIVE_SLOT || !inventory.CanPutInSlot(item, slot) || !inventory.Slot(slot, item))
			return;
	}
	m_grab_time = -1.f;
	inventory.Activate(item->CurrSlot());
}

CActorMelee::SArm CActorMelee::SideArm(int side, const SArm& right) const
{
	SArm arm = right;

	// raising and lowering
	const float down = 1.f - EaseInOut(m_raise);
	arm.wrist.y -= LOWERED_DROP * down;
	arm.wrist.z -= 0.06f * down;
	arm.shoulder.y -= 0.08f * down;

	// walking
	Fvector velocity = m_actor.character_physics_support()->movement()->GetVelocity();
	velocity.y = 0.f;
	const float walk = _min(velocity.magnitude() / 5.f, 1.f);
	const float phase = m_walk_phase + (side ? PI : 0.f);
	arm.wrist.y += 0.008f * walk * _abs(_sin(m_walk_phase));
	arm.wrist.z += 0.012f * walk * _sin(phase);

	if (!side)
	{
		arm.wrist.x = -arm.wrist.x;
		arm.fingers.x = -arm.fingers.x;
		arm.palm.x = -arm.palm.x;
		arm.shoulder.x = -arm.shoulder.x;
		arm.elbow.x = -arm.elbow.x;
	}

	arm.wrist.x -= m_sway.x;
	arm.wrist.y -= m_sway.y;
	return arm;
}

bool CActorMelee::LoadHands()
{
	const shared_str name = g_player_hud ? g_player_hud->HandsVisual() : shared_str();
	if (!name.size())
		return false;
	if (m_model && m_model_name == name)
		return true;

	ReleaseHands();
	IRenderVisual* visual = ::Render->model_Create(name.c_str());
	m_model = PKinematics(visual);
	if (!m_model)
	{
		::Render->model_Delete(visual);
		return false;
	}
	m_model_name = name;

	// the bones are filled here, not by animations
	for (u16 i = 0; i < m_model->LL_BoneCount(); ++i)
		m_model->LL_GetBoneInstance(i).set_callback(bctCustom, nullptr, nullptr, TRUE);
	return true;
}

void CActorMelee::ReleaseHands()
{
	if (!m_model)
		return;

	for (u16 i = 0; i < m_model->LL_BoneCount(); ++i)
		m_model->LL_GetBoneInstance(i).reset_callback();

	IRenderVisual* visual = m_model->dcast_RenderVisual();
	::Render->model_Delete(visual);
	m_model			= nullptr;
	m_model_name	= nullptr;
}

void CActorMelee::RenderHands(const Fmatrix& transform)
{
	if (m_raise <= 0.f || !LoadHands())
		return;

	SHandsRig rig(*m_model);
	const float block = EaseInOut(m_block);
	for (int side = 0; side < 2; ++side)
		rig.Arm(side, SideArm(side, MixArm(m_hands[side].pose, BLOCK, block)));
	rig.Apply();

	Fmatrix M = transform;
	::Render->set_Transform(&M);
	::Render->add_Visual(m_model->dcast_RenderVisual());
}

bool CActorMelee::PosesActor() const
{
	return m_raise > 0.f;
}

// the arms of the actor model repeat the first person hands
void CActorMelee::PoseActorVisual(IKinematics& K) const
{
	if (!PosesActor())
		return;

	// axes of the view in the space of the model
	Fvector forward = m_actor.cam_Active()->Direction();
	if (m_actor.active_cam() == eacFreeLook)
		forward = m_actor.XFORM().k;

	Fmatrix to_model;
	to_model.invert(m_actor.XFORM());
	to_model.transform_dir(forward);
	forward.normalize_safe();

	Fvector right, up;
	right.crossproduct(Fvector().set(0, 1, 0), forward);
	right.normalize_safe();
	up.crossproduct(forward, right);

	const auto to_view = [&](const Fvector& v) -> Fvector
	{
		Fvector result;
		result.mul(right, v.x);
		result.mad(up, v.y);
		result.mad(forward, v.z);
		return result;
	};

	const float weight = EaseInOut(m_raise);
	const float block = EaseInOut(m_block);
	for (int side = 0; side < 2; ++side)
	{
		const u16 upperarm	= K.LL_BoneID(side ? "bip01_r_upperarm" : "bip01_l_upperarm");
		const u16 forearm	= K.LL_BoneID(side ? "bip01_r_forearm" : "bip01_l_forearm");
		const u16 hand		= K.LL_BoneID(side ? "bip01_r_hand" : "bip01_l_hand");
		if (upperarm == BI_NONE || forearm == BI_NONE || hand == BI_NONE)
			continue;

		const SArm arm = SideArm(side, MixArm(m_hands[side].pose, BLOCK, block));

		const Fvector S = K.LL_GetBoneInstance(upperarm).mTransform.c;
		const Fvector E0 = K.LL_GetBoneInstance(forearm).mTransform.c;
		const Fvector W0 = K.LL_GetBoneInstance(hand).mTransform.c;

		Fvector offset;
		offset.sub(arm.wrist, arm.shoulder);
		Fvector W = Fvector().add(S, to_view(offset));
		const Fvector E = SolveElbow(S, W, to_view(arm.elbow), S.distance_to(E0), E0.distance_to(W0));

		AimBone(K, upperarm, forearm, DirectionTo(S, E), weight);
		AimBone(K, forearm, hand, DirectionTo(K.LL_GetBoneInstance(forearm).mTransform.c, W), weight);
	}
}

CObject* CActorMelee::FindTarget(float range, u16& bone, Fvector& bone_pos, Fvector& point, bool head)
{
	Fvector origin = m_actor.cam_Active()->Position();
	Fvector dir = m_actor.cam_Active()->Direction();
	if (m_actor.active_cam() != eacFirstEye)
	{
		origin = m_actor.Position();
		origin.y += 1.6f;
		if (m_actor.active_cam() == eacFreeLook)
			dir = m_actor.XFORM().k;
	}
	dir.normalize_safe();

	bone = BI_NONE;
	bone_pos.set(0, 0, 0);

	const auto local_point = [&](CObject& object, IKinematics& K)
	{
		Fmatrix world, inverted;
		world.mul_43(object.XFORM(), K.LL_GetTransform(bone));
		inverted.invert(world);
		inverted.transform_tiny(bone_pos, point);
	};

	CObject* aimed = nullptr;
	collide::rq_result R;
	if (Level().ObjectSpace.RayPick(origin, dir, range, collide::rqtBoth, R, &m_actor))
	{
		point.mad(origin, dir, R.range);
		if (!R.O)
			return nullptr;

		CGameObject* object = R.O->cast_game_object();
		if (object && object->cast_physics_shell_holder())
		{
			IKinematics* K = PKinematics(R.O->Visual());
			if (K && R.element >= 0 && R.element < K->LL_BoneCount())
			{
				bone = u16(R.element);
				local_point(*R.O, *K);
			}
			CEntityAlive* entity = object->cast_entity_alive();
			if (entity && entity->g_Alive())
				return R.O;
			aimed = R.O;
		}
	}

	// the closest creature in front, so that the punch does not miss by a little
	Fvector forward = { dir.x, 0.f, dir.z };
	if (forward.magnitude() < 0.35f)
		return aimed;
	forward.normalize();

	xr_vector<CObject*> nearest;
	Level().ObjectSpace.GetNearest(nearest, origin, range + 2.f, &m_actor);

	CObject* best = nullptr;
	float best_distance = flt_max;
	for (CObject* object : nearest)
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
		if (to.y < -1.8f || to.y > 0.6f)
			continue;

		Fvector flat = { to.x, 0.f, to.z };
		const float length = flat.magnitude();
		const float distance = length - _min(object->Radius() * 0.3f, 0.4f);
		if (distance > range || distance >= best_distance)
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

		best = object;
		best_distance = distance;
		point = center;
	}

	if (!best)
		return aimed;

	bone = BI_NONE;
	bone_pos.set(0, 0, 0);
	if (IKinematics* K = PKinematics(best->Visual()))
	{
		bone = K->LL_BoneID(head ? "bip01_head" : "bip01_spine1");
		if (bone == BI_NONE)
			bone = K->LL_GetBoneRoot();
	}
	return best;
}

void CActorMelee::Punch(int side)
{
	const SHand& hand = m_hands[side];
	const float charge = hand.charge;
	const float side_sign = side ? 1.f : -1.f;

	switch (hand.technique)
	{
	case eStraight:	Jolt(0.3f + charge, side_sign * 0.4f, side_sign * 0.5f, 1.f + 2.f * charge);	break;
	case eHook:		Jolt(0.f, -side_sign * (1.2f + 1.5f * charge), -side_sign * (1.f + charge), 0.f);	break;
	default:		Jolt(1.2f + 1.5f * charge, 0.f, side_sign * 0.6f, 0.f);						break;
	}

	u16 bone;
	Fvector bone_pos, point;
	CObject* target = FindTarget(m_range, bone, bone_pos, point, hand.technique != eStraight);
	CGameObject* object = target ? target->cast_game_object() : nullptr;
	if (!object)
	{
		// a punch into a wall
		collide::rq_result R;
		if (Level().ObjectSpace.RayPick(m_actor.cam_Active()->Position(), m_actor.cam_Active()->Direction(), 0.8f, collide::rqtStatic, R, &m_actor))
		{
			point.mad(m_actor.cam_Active()->Position(), m_actor.cam_Active()->Direction(), R.range);
			PlayAt(m_hit_sounds[::Random.randI(3)], point, 0.8f);
		}
		return;
	}

	CEntityAlive* entity = object->cast_entity_alive();
	const bool alive = entity && entity->g_Alive();
	CCustomMonster* monster = object->cast_custom_monster();
	const bool protected_ = object->cast_trader() || (monster && monster->invulnerable());
	CAI_Stalker* stalker = object->cast_stalker();

	float power = 0.001f;
	if (alive && !protected_)
	{
		if (stalker)
		{
			float damage = m_damage + m_charge_damage * charge;
			IKinematics* K = PKinematics(stalker->Visual());
			if (K && bone != BI_NONE && bone == K->LL_BoneID("bip01_head"))
				damage *= m_head_damage;

			// a fist does not kill at once: first the enemy falls down unconscious
			const float health = stalker->GetfHealth();
			if (!stalker->wounded())
			{
				stalker->SetfHealth(_max(health - damage, _min(health, m_knockout_health)));
				stalker->MeleeStun(m_stun_time + m_charge_stun_time * charge, hand.technique != eStraight);
			}
			else if (health - damage > 0.01f)
				stalker->SetfHealth(health - damage);
			else if (OnServer())
				stalker->KillEntity(m_actor.ID());
		}
		else
			power = m_monster_power * (0.6f + charge);
	}

	Fvector dir = m_actor.cam_Active()->Direction();
	if (hand.technique == eHook)
		dir.mad(Fvector().set(dir.z, 0.f, -dir.x), -side_sign);
	else if (hand.technique == eUppercut)
		dir.y += 1.f;
	dir.normalize_safe();

	NET_Packet P;
	SHit hit;
	hit.GenHeader(GE_HIT, object->ID());
	hit.whoID				= m_actor.ID();
	hit.weaponID			= m_actor.ID();
	hit.dir					= dir;
	hit.power				= protected_ ? 0.f : (entity ? power : 0.05f + 0.1f * charge);
	hit.boneID				= (bone == BI_NONE) ? 0 : bone;
	hit.p_in_bone_space		= bone_pos;
	hit.impulse				= m_object_impulse * (1.f + 2.f * charge);
	hit.hit_type			= ALife::eHitTypeStrike;
	hit.armor_piercing		= 0.f;
	hit.aim_bullet			= false;
	hit.Write_Packet(P);
	m_actor.u_EventSend(P);

	PlayAt(m_hit_sounds[::Random.randI(3)], point, 1.25f - 0.35f * charge);
}

// snatches the weapon out of the hands of the enemy
void CActorMelee::Grab()
{
	u16 bone;
	Fvector bone_pos, point;
	CObject* target = FindTarget(m_grab_range, bone, bone_pos, point, false);
	CGameObject* object = target ? target->cast_game_object() : nullptr;
	CAI_Stalker* stalker = object ? object->cast_stalker() : nullptr;
	if (!stalker || !stalker->g_Alive() || stalker->invulnerable())
		return;

	PIItem item = stalker->inventory().ActiveItem();
	CWeapon* weapon = item ? item->object().cast_weapon() : nullptr;
	if (!weapon || item->IsQuestItem())
		return;

	// stops firing and staggers, the weapon goes over
	stalker->MeleeStun(m_grab_stun_time, false);

	NET_Packet P;
	CGameObject::u_EventGen(P, GE_TRADE_SELL, stalker->ID());
	P.w_u16(item->object().ID());
	CGameObject::u_EventSend(P);

	CGameObject::u_EventGen(P, GE_TRADE_BUY, m_actor.ID());
	P.w_u16(item->object().ID());
	CGameObject::u_EventSend(P);

	m_taken_item = item->object().ID();
	m_taken_time = 0.f;

	// the enemy knows who did it
	SHit hit;
	hit.GenHeader(GE_HIT, stalker->ID());
	hit.whoID				= m_actor.ID();
	hit.weaponID			= m_actor.ID();
	hit.dir					= m_actor.cam_Active()->Direction();
	hit.power				= 0.001f;
	hit.boneID				= (bone == BI_NONE) ? 0 : bone;
	hit.p_in_bone_space		= bone_pos;
	hit.impulse				= 20.f;
	hit.hit_type			= ALife::eHitTypeStrike;
	hit.armor_piercing		= 0.f;
	hit.aim_bullet			= false;
	hit.Write_Packet(P);
	m_actor.u_EventSend(P);

	Jolt(-1.f, 0.f, 1.f, -2.f);
	PlayAt(m_hit_sounds[::Random.randI(3)], point, 1.5f);
}

bool CActorMelee::IsBlocking() const
{
	return m_block_held && m_block > 0.5f && FistsUp();
}

void CActorMelee::OnIncomingHit(SHit& hit)
{
	if (!hit.who || hit.who == &m_actor || hit.damage() <= 0.f)
		return;

	if (hit.hit_type != ALife::eHitTypeStrike && hit.hit_type != ALife::eHitTypeWound && hit.hit_type != ALife::eHitTypeWound_2)
		return;

	CGameObject* attacker = hit.who->cast_game_object();
	if (!attacker || !attacker->cast_entity_alive())
		return;

	// the head jerks from a blow of a human
	const bool human = hit.hit_type == ALife::eHitTypeStrike && attacker->cast_stalker();
	if (human)
		Play(m_hit_sounds[::Random.randI(3)], 0.85f);

	if (!IsBlocking())
	{
		if (human)
			Jolt(-4.f, ::Random.randF(-2.f, 2.f), ::Random.randF(-3.f, 3.f), 0.f);
		return;
	}

	// only from the front and close
	Fvector to;
	to.sub(attacker->Position(), m_actor.Position());
	to.y = 0.f;
	const float distance = to.magnitude();
	if (distance > 4.f)
		return;

	Fvector view = m_actor.cam_Active()->Direction();
	view.y = 0.f;
	if (distance > 0.1f && to.normalize_safe().dotproduct(view.normalize_safe()) < 0.3f)
		return;

	if (m_actor.conditions().GetPower() < m_block_power_cost)
		return;
	m_actor.conditions().ChangePower(-m_block_power_cost);

	hit.power *= m_block_damage;
	hit.impulse *= 0.3f;

	Jolt(-1.5f, 0.f, ::Random.randF(-1.5f, 1.5f), 0.f);
	if (!human)
		Play(m_hit_sounds[::Random.randI(3)], 0.7f);
}

void CActorMelee::Jolt(float pitch, float yaw, float roll, float fov)
{
	m_jolt_pitch += pitch;
	m_jolt_yaw += yaw;
	m_jolt_roll += roll;
	m_jolt_fov += fov;
}

void CActorMelee::CameraOffset(float& pitch, float& yaw, float& roll, float& fov) const
{
	pitch = m_jolt_pitch;
	yaw = m_jolt_yaw;
	roll = m_jolt_roll;
	fov = m_jolt_fov;

	// the head leans into the dodge
	if (m_dodge_time >= 0.f)
	{
		const float k = _sin(PI * _min(m_dodge_time / m_dodge_duration, 1.f));
		roll += m_dodge_side * m_dodge_roll * k;
		fov += 4.f * k;
	}
}

bool CActorMelee::MovesCamera() const
{
	return m_dodge_time >= 0.f || _abs(m_jolt_pitch) > 0.01f || _abs(m_jolt_yaw) > 0.01f
		|| _abs(m_jolt_roll) > 0.01f || _abs(m_jolt_fov) > 0.01f;
}

void CActorMelee::Play(ref_sound& sound, float frequency)
{
	sound.play(&m_actor, sm_2D);
	sound.set_frequency(frequency);
}

void CActorMelee::PlayAt(ref_sound& sound, const Fvector& position, float frequency)
{
	sound.play_at_pos(&m_actor, position);
	sound.set_frequency(frequency);
}
