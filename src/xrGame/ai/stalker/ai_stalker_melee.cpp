#include "StdAfx.h"
#include "ai_stalker.h"

#include "../../Actor.h"
#include "../../BonePose.h"
#include "../../Hit.h"
#include "../../Inventory.h"
#include "../../Level.h"
#include "../../Weapon.h"
#include "../../../xrEngine/xr_level_controller.h"
#include "../../enemy_manager.h"
#include "../../memory_manager.h"
#include "../../../Include/xrRender/Kinematics.h"

// Stun from punches and the rifle butt strike of the stalkers, see CActorMelee

namespace
{
	const float BUTT_HIT_TIME	= 0.36f;
	const float BUTT_LENGTH		= 0.75f;

	// the torso during the butt strike: time, turn to the right, lean forward (degrees)
	const Fvector BUTT_POSES[] =
	{
		{ 0.00f,   0.f,  0.f },
		{ 0.24f,  35.f, -8.f },
		{ 0.36f, -40.f, 22.f },
		{ 0.48f, -40.f, 22.f },
		{ 0.75f,   0.f,  0.f },
	};
}

void CAI_Stalker::MeleeStun(float duration, bool head)
{
	if (!g_Alive() || wounded())
		return;

	const u32 end = Device.dwTimeGlobal + u32(duration * 1000.f);
	m_stun_end		= _max(m_stun_end, end);
	m_stun_head		= head;
	m_butt_time		= -1.f;
	inventory().Action(kWPN_FIRE, CMD_STOP);
}

bool CAI_Stalker::MeleeStunned() const
{
	return Device.dwTimeGlobal < m_stun_end && g_Alive() && !wounded();
}

bool CAI_Stalker::MeleeBusy() const
{
	return MeleeStunned() || (m_butt_time >= 0.f && g_Alive());
}

void CAI_Stalker::UpdateMeleeAttack()
{
	if (!IsGameTypeSingle() || !g_Alive() || wounded() || MeleeStunned())
	{
		m_butt_time = -1.f;
		return;
	}

	CActor* actor = Actor();
	if (!actor || !actor->g_Alive() || actor->Holder())
	{
		m_butt_time = -1.f;
		return;
	}

	Fvector to;
	to.sub(actor->Position(), Position());
	const float height = _abs(to.y);
	to.y = 0.f;
	const float distance = to.magnitude();
	to.normalize_safe();

	Fvector forward = XFORM().k;
	forward.y = 0.f;
	forward.normalize_safe();
	const float facing = forward.dotproduct(to);

	PIItem item = inventory().ActiveItem();
	CWeapon* weapon = item ? item->object().cast_weapon() : nullptr;

	if (m_butt_time >= 0.f)
	{
		m_butt_time += Device.fTimeDelta;
		if (!m_butt_hit && m_butt_time >= BUTT_HIT_TIME)
		{
			m_butt_hit = true;
			// the actor may have moved away
			if (weapon && distance < 2.f && height < 1.2f && facing > 0.4f)
			{
				const float power = READ_IF_EXISTS(pGameGlobals, r_float, "actor_melee", "npc_butt_power", 0.25f);

				u16 bone = 0;
				if (IKinematics* K = PKinematics(actor->Visual()))
				{
					bone = K->LL_BoneID("bip01_spine1");
					if (bone == BI_NONE)
						bone = K->LL_GetBoneRoot();
				}

				NET_Packet P;
				SHit hit;
				hit.GenHeader(GE_HIT, actor->ID());
				hit.whoID				= ID();
				hit.weaponID			= weapon->ID();
				hit.dir					= to;
				hit.power				= power;
				hit.boneID				= bone;
				hit.p_in_bone_space.set(0.f, 0.f, 0.f);
				hit.impulse				= 40.f;
				hit.hit_type			= ALife::eHitTypeStrike;
				hit.armor_piercing		= 0.f;
				hit.aim_bullet			= true;		// shows where it came from
				hit.Write_Packet(P);
				u_EventSend(P);
			}
		}
		if (m_butt_time >= BUTT_LENGTH)
			m_butt_time = -1.f;
		return;
	}

	if (Device.dwTimeGlobal < m_butt_next || !weapon || item->object().cast_weapon_knife())
		return;
	if (distance > 1.6f || height > 1.f || facing < 0.7f)
		return;
	if (memory().enemy().selected() != actor || critically_wounded() || get_current_smart_cover())
		return;
	if (!READ_IF_EXISTS(pGameGlobals, r_bool, "actor_melee", "npc_butt", true))
		return;

	inventory().Action(kWPN_FIRE, CMD_STOP);
	m_butt_time		= 0.f;
	m_butt_hit		= false;
	m_butt_next		= Device.dwTimeGlobal + u32(::Random.randI(2500, 4500));
}

void CAI_Stalker::PoseMeleeAttack()
{
	if (m_butt_time < 0.f || !g_Alive())
		return;

	IKinematics* K = PKinematics(Visual());
	if (!K)
		return;
	const u16 spine = K->LL_BoneID("bip01_spine1");
	if (spine == BI_NONE)
		return;

	u32 i = 0;
	while (i + 2 < sizeof(BUTT_POSES) / sizeof(BUTT_POSES[0]) && m_butt_time > BUTT_POSES[i + 1].x)
		++i;
	float t = (m_butt_time - BUTT_POSES[i].x) / (BUTT_POSES[i + 1].x - BUTT_POSES[i].x);
	clamp(t, 0.f, 1.f);
	Fvector pose;
	pose.lerp(BUTT_POSES[i], BUTT_POSES[i + 1], t);

	// this is called several times per frame, the pose must not pile up
	K->CalculateBones_Invalidate();
	K->CalculateBones(TRUE);

	const float turn = deg2rad(pose.y);
	const float lean = deg2rad(pose.z);
	Fvector pivot = K->LL_GetBoneInstance(spine).mTransform.c;
	BonePose::RotateSubtree(*K, spine, pivot, Fvector().set(0.f, 0.f, 1.f), Fvector().set(_sin(turn), 0.f, _cos(turn)));
	BonePose::RotateSubtree(*K, spine, pivot, Fvector().set(0.f, 1.f, 0.f), Fvector().set(0.f, _cos(lean), _sin(lean)));
}
