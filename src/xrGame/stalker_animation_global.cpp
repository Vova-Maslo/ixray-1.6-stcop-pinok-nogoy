////////////////////////////////////////////////////////////////////////////
//	Module 		: stalker_animation_global.cpp
//	Created 	: 25.02.2003
//  Modified 	: 19.11.2004
//	Author		: Dmitriy Iassenev
//	Description : Stalker animation manager : global animations
////////////////////////////////////////////////////////////////////////////

#include "StdAfx.h"
#include "stalker_animation_manager.h"
#include "ai/stalker/ai_stalker.h"
#include "Inventory.h"
#include "FoodItem.h"
#include "property_storage.h"
#include "stalker_movement_manager_smart_cover.h"
#include "ai/stalker/ai_stalker_space.h"
#include "stalker_animation_data.h"
#include "Weapon.h"
#include "stalker_animation_names.h"
#include "Missile.h"
#include "stalker_animation_manager_impl.h"

using namespace StalkerSpace;

void CStalkerAnimationManager::global_play_callback			(CBlend *blend)
{
	CAI_Stalker					*object = (CAI_Stalker*)blend->CallbackParam;
	VERIFY						(object);

	CStalkerAnimationManager	&manager = object->animation();
	CStalkerAnimationPair		&pair = manager.global();
	pair.on_animation_end		();

	// the end of a stagger is not the end of the animation the script waits for
	if (object->MeleeStunned())
		return;

//	std::pair<LPCSTR,LPCSTR>	pair_id = smart_cast<IKinematicsAnimated*>(object->Visual())->LL_MotionDefName_dbg(blend->motionID);
//	Msg							("[%6d] global callback [%s][%s]", Device.dwTimeGlobal, pair_id.first, pair_id.second);

	if (!manager.m_global_callback)
		return;

	manager.m_call_global_callback	= true;
}

MotionID CStalkerAnimationManager::global_critical_hit		()
{
	if (!object().critically_wounded())
		return					(MotionID());

	if (global().animation())
		return					(global().animation());

	CWeapon						*weapon = smart_cast<CWeapon*>(object().inventory().ActiveItem());
	VERIFY2						(
		weapon,
		make_string<const char*>(
			"current active item: %s",
			object().inventory().ActiveItem() ? 
			*object().inventory().ActiveItem()->object().cName() : 
			"no active item"
		)
	);

	u32 animation_slot = 1;

	if (weapon)
		animation_slot = weapon->animation_slot();

	VERIFY						(animation_slot >= 1);
	VERIFY						(animation_slot <= 3);

	return						(
		global().select(
			m_data_storage->m_part_animations.A[
				eBodyStateStand
			].m_global.A[
				object().critical_wound_type() + 6*(animation_slot - 1)
			].A,
			&object().critical_wound_weights()
		)
	);
}

MotionID CStalkerAnimationManager::global_melee_stun		()
{
	// the same stagger until it ends, then the next one
	if (m_stun_motion && global().animation() == m_stun_motion && global().blend())
		return					(m_stun_motion);

	u32							animation_slot = 1;
	CWeapon						*weapon = smart_cast<CWeapon*>(object().inventory().ActiveItem());
	if (weapon)
		animation_slot			= weapon->animation_slot();
	clamp						(animation_slot, u32(1), u32(3));

	const u32					type = object().MeleeStunHead() ? critical_wound_type_head : critical_wound_type_torso;
	m_stun_motion				= global().select(
		m_data_storage->m_part_animations.A[eBodyStateStand].m_global.A[type + 6*(animation_slot - 1)].A
	);
	return						(m_stun_motion);
}

MotionID CStalkerAnimationManager::assign_global_animation	(bool &animation_movement_controller)
{
	if (object().MeleeStunned()) {
		animation_movement_controller	= false;
		return					(global_melee_stun());
	}

	if (m_global_selector)
		return					(m_global_selector(animation_movement_controller));

	animation_movement_controller	= false;

	if (eMentalStatePanic != object().movement().mental_state())
		return					(global_critical_hit());

	if (fis_zero(object().movement().speed(object().character_physics_support()->movement())))
		return					(MotionID());

	EBodyState b_state = body_state();
	if (eMovementTypeRun == object().movement().movement_type() && b_state == eBodyStateStand)
		return (MotionID());

	return global().select(m_data_storage->m_part_animations.A[b_state].m_global.A[1].A);
}
