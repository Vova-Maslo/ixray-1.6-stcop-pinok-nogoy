#include "StdAfx.h"
#include "ActorKick.h"

#include "Actor.h"
#include "ActorCondition.h"
#include "ActorEffector.h"
#include "CustomMonster.h"
#include "Entity.h"
#include "entity_alive.h"
#include "Hit.h"
#include "Level.h"
#include "PhysicsShellHolder.h"
#include "../Include/xrRender/Kinematics.h"
#include "../Include/xrRender/RenderVisual.h"
#include "../xrEngine/bone.h"
#include "../xrEngine/CameraBase.h"
#include "../xrEngine/Effector.h"
#include "../xrPhysics/PhysicsShell.h"

namespace
{
	const ECamEffectorType	KICK_CAM_EFFECTOR	= (ECamEffectorType)0x4B43;

	// The animation: directions of the thigh, the shin and the foot in the view space
	// (x - right, y - up, z - forward).
	struct SKickKey
	{
		float	time;
		float	weight;
		Fvector	thigh;
		Fvector	shin;
		Fvector	foot;
	};

	const SKickKey KICK_KEYS[] =
	{
		//	time	weight	thigh						shin						foot
		{	0.00f,	0.f,	{ 0.00f,-1.00f, 0.10f},		{0.00f,-1.00f,-0.10f},		{0.00f,-0.30f, 1.00f}	},
		{	0.12f,	1.f,	{ 0.08f,-0.15f, 1.00f},		{0.00f,-1.00f,-0.15f},		{0.00f, 0.20f, 1.00f}	},	// chamber
		{	0.22f,	1.f,	{-0.10f, 0.00f, 1.00f},		{-0.08f, 0.14f, 1.00f},		{0.00f, 1.00f, 0.25f}	},	// impact
		{	0.31f,	1.f,	{-0.10f, 0.08f, 1.00f},		{-0.08f, 0.20f, 1.00f},		{0.00f, 1.00f, 0.15f}	},	// follow through
		{	0.46f,	1.f,	{ 0.05f,-0.30f, 1.00f},		{0.00f,-1.00f,-0.05f},		{0.00f, 0.30f, 1.00f}	},	// retract
		{	0.68f,	0.f,	{ 0.00f,-1.00f, 0.10f},		{0.00f,-1.00f,-0.10f},		{0.00f,-0.30f, 1.00f}	},
	};
	const u32	KICK_KEYS_COUNT		= sizeof(KICK_KEYS) / sizeof(KICK_KEYS[0]);
	const float	KICK_ANIM_LENGTH	= 0.68f;
	const float	KICK_ANIM_IMPACT	= 0.22f;

	float Smooth(float t)
	{
		return t * t * (3.f - 2.f * t);
	}

	SKickKey SampleKick(float time)
	{
		u32 i = 0;
		while (i + 2 < KICK_KEYS_COUNT && time > KICK_KEYS[i + 1].time)
			++i;

		const SKickKey& a = KICK_KEYS[i];
		const SKickKey& b = KICK_KEYS[i + 1];
		float t = (time - a.time) / (b.time - a.time);
		clamp(t, 0.f, 1.f);
		// the strike itself accelerates into the target, everything else is eased
		t = (i == 1) ? t * t * (2.f - t) : Smooth(t);

		SKickKey R;
		R.time		= time;
		R.weight	= a.weight + (b.weight - a.weight) * t;
		R.thigh.lerp(a.thigh, b.thigh, t);
		R.shin.lerp(a.shin, b.shin, t);
		R.foot.lerp(a.foot, b.foot, t);
		return R;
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

	// the body leans back a little and the view shakes on impact
	class CKickCameraEffector : public CEffectorCam
	{
		CActorKick&		m_kick;
		float			m_elapsed;

	public:
		CKickCameraEffector(CActorKick& kick) :
			CEffectorCam(KICK_CAM_EFFECTOR, kick.Duration()), m_kick(kick), m_elapsed(0.f) {}

		virtual BOOL ProcessCam(SCamEffectorInfo& info) override
		{
			fLifeTime	-= Device.fTimeDelta;
			m_elapsed	+= Device.fTimeDelta;

			float progress = m_elapsed / m_kick.Duration();
			clamp(progress, 0.f, 1.f);
			float angle = deg2rad(2.5f) * _sin(PI * progress);

			const float after_impact = m_elapsed - m_kick.ImpactTime();
			if (m_kick.HasConnected() && after_impact > 0.f)
				angle += deg2rad(1.2f) * _sin(after_impact * 75.f) * exp(-after_impact * 14.f);

			const Fvector d = info.d;
			const Fvector n = info.n;
			info.d.mul(d, _cos(angle)).mad(n, _sin(angle));
			info.n.mul(n, _cos(angle)).mad(d, -_sin(angle));

			return Valid();
		}
	};
}

CActorKick::CActorKick(CActor& actor) :
	m_actor(actor),
	m_time(-1.f),
	m_cooldown(0.f),
	m_impact_done(false),
	m_connected(false),
	m_legs(nullptr)
{
	Load();
}

CActorKick::~CActorKick()
{
	ReleaseLegs();
	m_swing_sound.destroy();
	m_hit_sound.destroy();
}

void CActorKick::Load()
{
	const auto read = [](LPCSTR line, float def) -> float
	{
		return READ_IF_EXISTS(pGameGlobals, r_float, "actor_kick", line, def);
	};

	m_range				= read("range", 2.0f);
	m_cone_cos			= _cos(deg2rad(read("cone_angle", 35.f)));
	m_kill_power		= read("kill_power", 100.f);
	m_hit_impulse		= read("hit_impulse", 200.f);
	m_launch_speed		= read("launch_speed", 12.f);
	m_launch_min_up		= read("launch_min_up", 0.3f);
	m_object_power		= read("object_power", 0.5f);
	m_object_impulse	= read("object_impulse", 350.f);
	m_power_cost		= read("power_cost", 0.04f);
	m_delay				= read("delay", 0.15f);
	m_speed				= _max(read("speed", 1.f), 0.1f);
	m_view_forward		= read("view_forward", 0.1f);
	m_view_up			= read("view_up", 0.12f);

	LPCSTR swing	= READ_IF_EXISTS(pGameGlobals, r_string, "actor_kick", "snd_swing", "actor\\kick_swing");
	LPCSTR hit		= READ_IF_EXISTS(pGameGlobals, r_string, "actor_kick", "snd_hit", "actor\\kick_hit");
	m_swing_sound.create(swing, st_Effect, sg_SourceType);
	m_hit_sound.create(hit, st_Effect, sg_SourceType);
}

float CActorKick::Duration() const
{
	return KICK_ANIM_LENGTH / m_speed;
}

float CActorKick::ImpactTime() const
{
	return KICK_ANIM_IMPACT / m_speed;
}

float CActorKick::Weight() const
{
	return IsActive() ? SampleKick(m_time * m_speed).weight : 0.f;
}

void CActorKick::Start()
{
	if (IsActive() || m_cooldown > 0.f)
		return;

	if (!m_actor.g_Alive() || m_actor.Holder() || (m_actor.GetMovementState(ACTOR_DEFS::eReal) & ACTOR_DEFS::mcClimb))
		return;

	// too exhausted to kick
	if (m_actor.conditions().GetPower() < m_power_cost)
		return;
	m_actor.conditions().ChangePower(-m_power_cost);

	m_time			= 0.f;
	m_impact_done	= false;
	m_connected		= false;

	if (m_actor.HasCameraEffector())
	{
		m_actor.Cameras().RemoveCamEffector(KICK_CAM_EFFECTOR);
		m_actor.Cameras().AddCamEffector(new CKickCameraEffector(*this));
	}

	m_swing_sound.play(&m_actor, sm_2D);
}

void CActorKick::Update()
{
	UpdateVictims();

	if (m_cooldown > 0.f)
		m_cooldown -= Device.fTimeDelta;

	if (!IsActive())
		return;

	if (!m_actor.g_Alive() || m_actor.Holder())
	{
		Reset();
		return;
	}

	m_time += Device.fTimeDelta;

	if (!m_impact_done && m_time >= ImpactTime())
	{
		m_impact_done = true;
		Impact();
	}

	if (m_time >= Duration())
	{
		m_time		= -1.f;
		m_cooldown	= m_delay;

		// drop the posed bones
		if (IKinematics* K = PKinematics(m_actor.Visual()))
			K->CalculateBones_Invalidate();
	}
}

void CActorKick::Reset()
{
	if (IsActive() && m_actor.HasCameraEffector())
		m_actor.Cameras().RemoveCamEffector(KICK_CAM_EFFECTOR);

	m_time		= -1.f;
	m_cooldown	= 0.f;
	m_victims.clear();
	ReleaseLegs();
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

void CActorKick::Impact()
{
	const Fvector origin	= m_actor.cam_Active()->Position();
	Fvector dir				= m_actor.cam_Active()->Direction();

	// third person cameras are behind the actor, kick from his head
	Fvector start = origin;
	if (m_actor.active_cam() != eacFirstEye)
	{
		start = m_actor.Position();
		start.y += 1.6f;
		if (m_actor.active_cam() == eacFreeLook)
			dir = m_actor.XFORM().k;
	}
	dir.normalize();

	u16		bone = BI_NONE;
	Fvector	bone_pos = { 0.f, 0.f, 0.f };
	Fvector	point;

	if (CObject* target = FindTarget(start, dir, bone, bone_pos, point))
	{
		HitTarget(*target, dir, bone, bone_pos);
		m_connected = true;
	}
	else
	{
		// a wall or other static geometry
		collide::rq_result R;
		if (!Level().ObjectSpace.RayPick(start, dir, m_range * 0.75f, collide::rqtStatic, R, &m_actor))
			return;
		point.mad(start, dir, R.range);
		m_connected = true;
	}

	m_hit_sound.play_at_pos(&m_actor, point);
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
	launch.y = _max(launch.y + 0.1f, m_launch_min_up);
	launch.normalize();

	if (entity && !protected_)
	{
		// has to be in the list before the hit is processed
		if (!IsVictim(object->ID()))
		{
			SVictim victim;
			victim.id			= object->ID();
			victim.age			= 0.f;
			victim.launch_age	= -1.f;
			victim.velocity.mul(launch, alive ? m_launch_speed : m_launch_speed * 0.7f);
			victim.force_kill	= alive;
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
	hit.impulse				= entity ? m_hit_impulse : m_object_impulse;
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

	const SKickKey key = SampleKick(m_time * m_speed);
	if (key.weight <= 0.f)
		return;

	const u16 thigh	= K.LL_BoneID("bip01_r_thigh");
	const u16 calf	= K.LL_BoneID("bip01_r_calf");
	const u16 foot	= K.LL_BoneID("bip01_r_foot");
	const u16 toe	= K.LL_BoneID("bip01_r_toe0");

	if (thigh == BI_NONE || calf == BI_NONE || foot == BI_NONE || !K.LL_GetBoneVisible(thigh))
		return;

	// the leg goes where the actor looks, in the space of the model
	Fvector view = m_actor.cam_Active()->Direction();
	if (m_actor.active_cam() == eacFreeLook)
		view = m_actor.XFORM().k;

	Fmatrix to_model;
	to_model.invert(m_actor.XFORM());
	to_model.transform_dir(view);
	view.normalize();

	float heading	= atan2(view.x, view.z);
	float pitch		= asin(_max(-1.f, _min(1.f, view.y)));
	clamp(heading, -1.4f, 1.4f);
	clamp(pitch, -0.6f, 0.7f);

	Fvector right, up, forward;
	forward.set(_sin(heading) * _cos(pitch), _sin(pitch), _cos(heading) * _cos(pitch));
	right.set(_cos(heading), 0.f, -_sin(heading));
	up.crossproduct(forward, right);

	const auto to_view = [&](const Fvector& v) -> Fvector
	{
		Fvector result;
		result.mul(right, v.x);
		result.mad(up, v.y);
		result.mad(forward, v.z);
		result.normalize();
		return result;
	};

	AimBone(K, thigh, calf, to_view(key.thigh), key.weight);
	AimBone(K, calf, foot, to_view(key.shin), key.weight);
	if (toe != BI_NONE)
		AimBone(K, foot, toe, to_view(key.foot), key.weight);
}

Fmatrix CActorKick::LegsTransform() const
{
	Fmatrix result = m_actor.XFORM();

	const float weight = Weight();
	if (weight > 0.f)
	{
		Fvector forward = m_actor.cam_Active()->Direction();
		forward.y = 0.f;
		if (forward.magnitude() > 0.001f)
			result.c.mad(forward.normalize(), m_view_forward * weight);
		result.c.y += m_view_up * weight;
	}

	return result;
}

void CActorKick::PoseActorVisual()
{
	if (!IsActive())
		return;

	if (IKinematics* K = PKinematics(m_actor.Visual()))
	{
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

void CActorKick::RenderOwnLegs()
{
	if (!IsActive())
		return;

	IKinematics* actor_model = PKinematics(m_actor.Visual());
	if (!actor_model)
		return;

	// the same model as the actor wears, only the kicking leg is left of it
	if (m_legs && m_legs_name != m_actor.cNameVisual())
		ReleaseLegs();

	if (!m_legs)
	{
		m_legs_name = m_actor.cNameVisual();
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
	const u16 thigh = m_legs->LL_BoneID("bip01_r_thigh");
	if (thigh == BI_NONE || bone_count != actor_model->LL_BoneCount())
		return;

	actor_model->CalculateBones(TRUE);

	for (u16 i = 0; i < bone_count; ++i)
		m_legs->LL_GetBoneInstance(i).mTransform.set(actor_model->LL_GetBoneInstance(i).mTransform);

	ApplyPose(*m_legs);

	// everything but the leg shrinks into the hip joint
	const Fvector hip = m_legs->LL_GetBoneInstance(thigh).mTransform.c;
	for (u16 i = 0; i < bone_count; ++i)
	{
		if (IsInSubtree(*m_legs, i, thigh))
			continue;

		Fmatrix& M = m_legs->LL_GetBoneInstance(i).mTransform;
		M.scale(0.001f, 0.001f, 0.001f);
		M.c = hip;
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
