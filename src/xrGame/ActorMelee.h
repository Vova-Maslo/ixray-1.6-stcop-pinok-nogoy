#pragma once

#include "../xrSound/Sound.h"

class CActor;
class CObject;
class IKinematics;
struct SHit;

// Unarmed combat and dodging of the actor:
//  - fists, they are raised when nothing is in the hands: left and right mouse button punch
//    with the left and the right hand, holding charges the punch; straight punches, hooks
//    and uppercuts alternate. Punches stun people instead of killing them at once
//  - both buttons together snatch the weapon out of the hands of a human enemy
//  - block with the hands, weakens close combat attacks
//  - dodge, a quick dash on a separate key
// The fists are not an item: the first person hands are a separate copy of the hands model
// posed procedurally, the same poses are applied to the arms of the actor model (third
// person view and shadow).
class CActorMelee
{
public:
	// pose of one arm in the camera space (x - right, y - up, z - forward, meters),
	// given for the right arm, the left one is mirrored
	struct SArm
	{
		Fvector		wrist;
		Fvector		fingers;	// direction of the straight fingers
		Fvector		palm;		// direction the palm looks to
		Fvector		shoulder;
		Fvector		elbow;		// where the elbow is bent to
		float		curl;		// 1 - fist, 0 - open hand
	};

	explicit		CActorMelee			(CActor& actor);
					~CActorMelee		();

	void			Load				();
	void			Reset				();
	void			Update				();

	// true - the key is used here
	bool			OnPress				(int cmd);
	bool			OnRelease			(int cmd);

	// weakens close combat hits which are blocked
	void			OnIncomingHit		(SHit& hit);
	bool			IsBlocking			() const;

	// first person hands, the render transform is the HUD camera
	void			RenderHands			(const Fmatrix& transform);
	// arms of the third person model, the bones have to be calculated already
	void			PoseActorVisual		(IKinematics& K) const;
	bool			PosesActor			() const;

	bool			IsDodging			() const { return m_dodge_time >= 0.f; }
	// velocity of the dodge now, horizontal
	Fvector			DodgeVelocity		() const;

	// camera movement, degrees
	void			CameraOffset		(float& pitch, float& yaw, float& roll, float& fov) const;
	bool			MovesCamera			() const;

private:
	enum ETechnique
	{
		eStraight = 0,
		eHook,
		eUppercut,
		eTechniqueCount
	};

	enum EPhase
	{
		ePhaseIdle = 0,
		ePhaseCharging,
		ePhaseStriking
	};

	struct SHand
	{
		EPhase		phase;
		ETechnique	technique;
		float		time;
		float		charge;
		bool		connected;
		SArm		pose;		// current
		SArm		start;		// at the beginning of the strike
	};

	bool			FistsAvailable		() const;
	bool			FistsUp				() const;
	void			StartCharge			(int side);
	void			StartStrike			(int side);
	void			StartGrab			();
	void			StartDodge			();
	void			UpdateHand			(int side, float dt);
	void			UpdateGrab			(float dt);
	void			UpdateTakenWeapon	();
	void			Punch				(int side);
	void			Grab				();
	void			Jolt				(float pitch, float yaw, float roll, float fov);
	void			Play				(ref_sound& sound, float frequency);
	void			PlayAt				(ref_sound& sound, const Fvector& position, float frequency);
	CObject*		FindTarget			(float range, u16& bone, Fvector& bone_pos, Fvector& point, bool head);
	SArm			SideArm				(int side, const SArm& right) const;

	bool			LoadHands			();
	void			ReleaseHands		();

	CActor&			m_actor;
	SHand			m_hands[2];		// 0 - left, 1 - right
	bool			m_lowered;		// the fists are put down by the player
	float			m_raise;		// 0 - hands are away, 1 - fists are up
	bool			m_block_held;
	float			m_block;
	float			m_grab_time;	// < 0 - not grabbing
	bool			m_grab_done;
	int				m_combo;
	float			m_combo_time;
	float			m_walk_phase;
	Fvector			m_sway;
	Fvector			m_last_dir;

	u16				m_taken_item;
	float			m_taken_time;

	float			m_dodge_time;	// < 0 - not dodging
	float			m_dodge_cooldown;
	Fvector			m_dodge_dir;
	float			m_dodge_side;

	float			m_jolt_pitch;
	float			m_jolt_yaw;
	float			m_jolt_roll;
	float			m_jolt_fov;

	IKinematics*	m_model;
	shared_str		m_model_name;

	ref_sound		m_swing_sound;
	ref_sound		m_hit_sounds[3];

	// settings, see section [actor_melee] in game_global.ltx
	float			m_range;
	float			m_cone_cos;
	float			m_charge_time;
	float			m_speed;
	float			m_damage;
	float			m_charge_damage;
	float			m_head_damage;
	float			m_knockout_health;
	float			m_stun_time;
	float			m_charge_stun_time;
	float			m_monster_power;
	float			m_object_impulse;
	float			m_punch_power_cost;
	float			m_grab_range;
	float			m_grab_stun_time;
	float			m_block_damage;
	float			m_block_power_cost;
	float			m_dodge_speed;
	float			m_dodge_duration;
	float			m_dodge_delay;
	float			m_dodge_power_cost;
	float			m_dodge_roll;
};
