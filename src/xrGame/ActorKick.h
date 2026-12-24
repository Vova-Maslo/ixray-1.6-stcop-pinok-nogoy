#pragma once

#include "../xrSound/Sound.h"

class CActor;
class IKinematics;

// Camera movement caused by a kick
struct SKickCamera
{
	float	pitch;		// degrees, positive - the view goes up
	float	yaw;		// degrees, positive - to the right
	float	roll;		// degrees, positive - to the right
	float	forward;	// meters
	float	side;		// meters, positive - to the right
	float	up;			// meters
	float	fov;		// degrees
};

// Kicks of the actor, in the manner of Shotokan karate:
//  - fumikomi		stomp down on the floor or on a lying enemy
//  - mae geri		front kick at the knees (gedan) or at the body (chudan)
//  - yoko geri		side thrust kick (kekomi) at the head
//  - ushiro mawashi geri	spinning hook kick, double press of the kick key
// Holding the key charges the kick. The kick is a procedural animation of the actor's own
// skeleton (first person legs, third person model and shadow) plus the hit and the launch.
class CActorKick
{
public:
	enum ETechnique
	{
		eStomp = 0,
		eMaeGedan,
		eMaeChudan,
		eYoko,
		eUshiro,
		eTechniqueCount
	};

	explicit		CActorKick			(CActor& actor);
					~CActorKick			();

	void			Load				();
	// the kick key is pressed / released
	void			Press				();
	void			Release				();
	void			Update				();
	void			Reset				();

	bool			IsActive			() const { return m_state != eIdle; }
	float			Weight				() const;
	float			Charge				() const { return m_charge; }
	// stamina needed for one kick now, depends on the carried weight
	float			PowerCost			() const;

	// current camera movement
	SKickCamera		Camera				() const;
	float			CameraScale			() const { return m_cam_scale; }
	float			CameraFovScale		() const { return m_cam_fov_scale; }

	// true while the object is being killed and thrown away by the kick
	bool			IsVictim			(u16 id) const;

	// third person model and shadow
	void			PoseActorVisual		();
	// first person legs while kicking, legs_visual - model of the HUD legs, may be empty
	void			RenderKickingLegs	(const shared_str& legs_visual);
	// removes the legs from the first person legs model, they are drawn separately
	void			HideLegs			(IKinematics& K) const;

private:
	enum EState
	{
		eIdle = 0,
		eCharging,	// the key is held, the knee is up
		ePending,	// the key is released, waiting whether it is a double press
		eStriking
	};

	struct SVictim
	{
		u16			id;
		float		age;
		float		launch_age;
		Fvector		velocity;
		bool		force_kill;
		bool		launch;
	};

	bool			CanKick				() const;
	void			Strike				();
	void			Finish				();
	void			AddCameraEffector	();

	// eye and view direction the kicks are aimed with
	void			AimRay				(Fvector& origin, Fvector& dir) const;
	ETechnique		ChooseTechnique		(float& aim_pitch) const;
	ETechnique		CheckSpace			(ETechnique technique) const;
	bool			IsFree				(const Fvector& from, const Fvector& dir, float distance) const;

	bool			TryHit				();
	void			HitWall				();
	CObject*		FindTarget			(const Fvector& origin, const Fvector& dir, u16& bone, Fvector& bone_pos, Fvector& point);
	CObject*		FindLyingTarget		(const Fvector& origin, u16& bone, Fvector& bone_pos, Fvector& point);
	void			HitTarget			(CObject& target, const Fvector& dir, u16 bone, const Fvector& bone_pos);
	void			PlayHit				(const Fvector& point);
	void			UpdateVictims		();

	// adds the kick pose on top of already calculated bones
	void			ApplyPose			(IKinematics& K) const;
	// render transform of the first person kicking legs
	Fmatrix			LegsTransform		() const;
	void			ReleaseLegs			();

	CActor&					m_actor;
	EState					m_state;
	ETechnique				m_technique;
	float					m_time;			// since the strike began
	float					m_hold;			// how long the key is held
	float					m_pending;		// time left for the second press
	float					m_cooldown;
	float					m_charge;		// 0..1
	float					m_aim_pitch;	// radians, up is positive
	bool					m_connected;
	float					m_connect_time;
	xr_vector<SVictim>		m_victims;
	xr_vector<CObject*>		m_nearest;

	IKinematics*			m_legs;
	shared_str				m_legs_name;

	ref_sound				m_swing_sound;
	ref_sound				m_spin_sound;
	ref_sound				m_stomp_sound;
	ref_sound				m_hit_sounds[3];

	// settings, see section [actor_kick] in game_global.ltx
	float					m_range;
	float					m_cone_cos;
	float					m_kill_power;
	float					m_hit_impulse;
	float					m_launch_speed;
	float					m_charge_launch_speed;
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
	float					m_charge_time;
	float					m_tap_time;
	float					m_double_tap_time;
	float					m_spin_space;
	float					m_wound_chance;
	float					m_wounded_health;
};
