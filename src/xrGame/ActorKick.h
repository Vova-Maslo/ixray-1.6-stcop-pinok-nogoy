#pragma once

#include "../xrSound/Sound.h"

class CActor;
class IKinematics;

// Leg kick of the actor.
// The kick is a procedural animation of the actor's own skeleton (first person legs,
// third person model and shadow) plus the hit and the launch of the victim.
class CActorKick
{
public:
	explicit		CActorKick			(CActor& actor);
					~CActorKick			();

	void			Load				();
	void			Start				();
	void			Update				();
	void			Reset				();

	bool			IsActive			() const { return m_time >= 0.f; }
	float			Weight				() const;
	float			Time				() const { return m_time; }
	float			Duration			() const;
	float			ImpactTime			() const;
	float			Speed				() const { return m_speed; }
	// stamina needed for one kick now, depends on the carried weight
	float			PowerCost			() const;
	bool			HasConnected		() const { return m_connected; }

	// true while the object is being killed and thrown away by the kick
	bool			IsVictim			(u16 id) const;

	// third person model and shadow
	void			PoseActorVisual		();
	// first person kicking leg, legs_visual - model of the HUD legs, may be empty
	void			RenderKickingLeg	(const shared_str& legs_visual);
	// adds the kick pose on top of already calculated bones
	void			ApplyPose			(IKinematics& K) const;
	// removes the kicking leg from the first person legs model, it is drawn separately
	void			HideKickingLeg		(IKinematics& K) const;
	// render transform of the first person legs
	Fmatrix			LegsTransform		() const;

private:
	struct SVictim
	{
		u16			id;
		float		age;
		float		launch_age;
		Fvector		velocity;
		bool		force_kill;
	};

	void			Impact				();
	CObject*		FindTarget			(const Fvector& origin, const Fvector& dir, u16& bone, Fvector& bone_pos, Fvector& point);
	void			HitTarget			(CObject& target, const Fvector& dir, u16 bone, const Fvector& bone_pos);
	void			UpdateVictims		();
	void			ReleaseLegs			();

	CActor&					m_actor;
	float					m_time;
	float					m_cooldown;
	bool					m_impact_done;
	bool					m_connected;
	xr_vector<SVictim>		m_victims;
	xr_vector<CObject*>		m_nearest;

	IKinematics*			m_legs;
	shared_str				m_legs_name;

	ref_sound				m_swing_sound;
	ref_sound				m_hit_sound;

	// settings, see section [actor_kick] in game_global.ltx
	float					m_range;
	float					m_cone_cos;
	float					m_kill_power;
	float					m_hit_impulse;
	float					m_launch_speed;
	float					m_launch_min_up;
	float					m_object_power;
	float					m_object_impulse;
	float					m_power_cost;
	float					m_overweight_cost;
	float					m_overweight_growth;
	float					m_cam_scale;
	float					m_cam_fov_scale;
	float					m_delay;
	float					m_speed;
	float					m_view_forward;
	float					m_view_up;
};
