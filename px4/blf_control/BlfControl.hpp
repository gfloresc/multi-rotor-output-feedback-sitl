/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file BlfControl.hpp
 *
 * blf_control: robust output-feedback control with predefined state boundaries
 * (barrier Lyapunov functions + extended high-gain observers) for multirotors.
 * Replaces mc_pos_control, mc_att_control, mc_rate_control and flight_mode_manager:
 * runs on every vehicle_attitude sample, measures only the position
 * (vehicle_local_position) and the attitude (vehicle_attitude) in output feedback,
 * and publishes normalized thrust/torque setpoints to the control allocator.
 * The vehicle is flown in Offboard mode (thrust_and_torque), takeoff and landing
 * included, with the module's own references.
 * With BLF_PX4 = 1 (scenario S2) the standard PX4 cascade flies instead: the module
 * publishes the same references as an offboard position setpoint, the disturbances
 * and the log.
 */

#pragma once

#include "BlfCore.hpp"

#include <lib/perf/perf_counter.h>
#include <px4_platform_common/defines.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/WorkItem.hpp>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/SubscriptionInterval.hpp>
#include <uORB/topics/actuator_motors.h>
#include <uORB/topics/blf_debug.h>
#include <uORB/topics/blf_wrench.h>
#include <uORB/topics/control_allocator_status.h>
#include <uORB/topics/offboard_control_mode.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/trajectory_setpoint.h>
#include <uORB/topics/vehicle_angular_velocity.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_attitude_setpoint.h>
#include <uORB/topics/vehicle_control_mode.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_thrust_setpoint.h>
#include <uORB/topics/vehicle_torque_setpoint.h>

using namespace time_literals;

class BlfControl : public ModuleBase<BlfControl>, public ModuleParams, public px4::WorkItem
{
public:
	BlfControl();
	~BlfControl() override;

	/** @see ModuleBase */
	static int task_spawn(int argc, char *argv[]);

	/** @see ModuleBase */
	static int custom_command(int argc, char *argv[]);

	/** @see ModuleBase */
	static int print_usage(const char *reason = nullptr);

	/** @see ModuleBase::print_status() */
	int print_status() override;

	bool init();

private:
	enum class State : uint8_t {
		Idle = blf_debug_s::STATE_IDLE,
		Takeoff = blf_debug_s::STATE_TAKEOFF,
		Hover = blf_debug_s::STATE_HOVER,
		Land = blf_debug_s::STATE_LAND,
		Touchdown = blf_debug_s::STATE_TOUCHDOWN,
	};

	/** quintic p(s) = sum c_k s^k from (p0, v0, a0) to (pT, 0, 0) in time T */
	struct Quintic {
		blf::Vec3 c[6] {};
		double T{1.0};
		void set(const blf::Vec3 &p0, const blf::Vec3 &v0, const blf::Vec3 &a0, const blf::Vec3 &pT, double T_);
		void eval(double s, blf::Vec3 &p, blf::Vec3 &v, blf::Vec3 &a) const;
	};

	void Run() override;

	void parametersUpdated();
	void readRotorGeometry();
	void setCommand(int32_t cmd);
	void updateStateMachine(hrt_abstime now);
	void scenarioReference(double t, blf::Vec3 &p, blf::Vec3 &v, blf::Vec3 &a);
	void computeDisturbance(double t, blf::Vec3 &Dv, blf::Vec3 &DU) const;
	blf::Vec3 computeWind(double t_scen, double dt);
	double stepSignal(hrt_abstime now) const;
	double secondsSince(hrt_abstime t0, hrt_abstime now) const { return (now > t0) ? (now - t0) * 1e-6 : 0.0; }

	// uORB
	uORB::SubscriptionCallbackWorkItem _vehicle_attitude_sub{this, ORB_ID(vehicle_attitude)};

	uORB::Subscription _actuator_motors_sub{ORB_ID(actuator_motors)};
	uORB::Subscription _control_allocator_status_sub{ORB_ID(control_allocator_status)};
	uORB::Subscription _vehicle_angular_velocity_sub{ORB_ID(vehicle_angular_velocity)};
	uORB::Subscription _vehicle_control_mode_sub{ORB_ID(vehicle_control_mode)};
	uORB::Subscription _vehicle_land_detected_sub{ORB_ID(vehicle_land_detected)};
	uORB::Subscription _vehicle_local_position_sub{ORB_ID(vehicle_local_position)};
	// BLF_PX4 = 1: setpoints of the PX4 cascade (logging)
	uORB::Subscription _vehicle_attitude_setpoint_sub{ORB_ID(vehicle_attitude_setpoint)};
	uORB::Subscription _vehicle_thrust_setpoint_sub{ORB_ID(vehicle_thrust_setpoint)};
	uORB::Subscription _vehicle_torque_setpoint_sub{ORB_ID(vehicle_torque_setpoint)};

	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 100_ms};

	uORB::Publication<blf_debug_s>                _blf_debug_pub{ORB_ID(blf_debug)};
	uORB::Publication<blf_wrench_s>               _blf_wrench_pub{ORB_ID(blf_wrench)};
	uORB::Publication<offboard_control_mode_s>    _offboard_control_mode_pub{ORB_ID(offboard_control_mode)};
	uORB::Publication<trajectory_setpoint_s>      _trajectory_setpoint_pub{ORB_ID(trajectory_setpoint)};
	uORB::Publication<vehicle_thrust_setpoint_s>  _vehicle_thrust_setpoint_pub{ORB_ID(vehicle_thrust_setpoint)};
	uORB::Publication<vehicle_torque_setpoint_s>  _vehicle_torque_setpoint_pub{ORB_ID(vehicle_torque_setpoint)};

	vehicle_control_mode_s _control_mode{};
	vehicle_land_detected_s _land_detected{};
	control_allocator_status_s _allocator_status{};

	State _state{State::Idle};
	bool _px4{false};                  ///< BLF_PX4 = 1: the PX4 cascade flies, this module gives reference/disturbance/log
	blf::Vec3 _Theta_sp{};             ///< BLF_PX4 = 1: attitude setpoint of mc_pos_control (Euler ZYX)

	// controller
	blf::Controller _ctl{};
	blf::Params _P{};
	bool _params_valid{false};
	hrt_abstime _t0{0};                ///< engagement time (time origin of the controller)

	// measurements
	hrt_abstime _last_att_sample{0};
	hrt_abstime _last_pos_sample{0};
	blf::Vec3 _p_meas{};
	blf::Vec3 _v_meas{};
	blf::Vec3 _omega{};
	blf::Vec3 _Theta{};
	bool _local_position_valid{false};
	double _dt{0.0};

	// reference and flight phases
	blf::Vec3 _p0{};                   ///< position at arming (ground)
	blf::Vec3 _p_hover{};              ///< hover point
	blf::Vec3 _p_d{}, _v_d{}, _a_d{};
	hrt_abstime _t_state_start{0};
	hrt_abstime _t_scen_start{0};
	bool _scenario_running{false};
	Quintic _takeoff{};
	Quintic _brake{};
	bool _brake_set{false};
	blf::Vec3 _land_start{};
	hrt_abstime _touchdown_candidate{0};
	double _touchdown_T0{0.0};
	bool _hold_d{false};

	// step test
	hrt_abstime _t_step_start{0};
	bool _step_running{false};
	int32_t _step_axis{0};

	// setpoints and applied wrench
	double _T_cmd{0.0};
	blf::Vec3 _tau_cmd{};
	float _thrust_norm{0.f};
	matrix::Vector3f _torque_norm{};
	hrt_abstime _last_sp_sample{0};
	bool _applied_valid{false};
	bool _applied_from_motors{false};
	double _T_applied{0.0};
	blf::Vec3 _tau_applied{};
	bool _have_alloc{false};	///< an allocator output has been received since the controller was engaged
	double _T_alloc{0.0};		///< thrust of the latest allocator output [N]
	blf::Vec3 _tau_alloc{};		///< torque of the latest allocator output [N m]
	uint32_t _module_sat_flags{0};

	// rotor geometry (CA_ROTOR*) for the applied wrench
	static constexpr int kMaxRotors = 8;
	int _num_rotors{0};
	double _rotor_thrust_z[kMaxRotors] {};    ///< Fz per unit rotor command [N] (negative up)
	blf::Vec3 _rotor_moment[kMaxRotors] {};   ///< moment per unit rotor command [N m]

	// disturbance
	blf::Vec3 _Dv_true{};
	blf::Vec3 _DU_true{};
	double _wind_mean{0.0};            ///< mean wind speed (first-order response to BLF_WIND_SPD) [m/s]
	blf::Vec3 _wind{};                 ///< wind velocity of the simulation (S3), NED [m/s]

	int32_t _last_cmd{0};
	hrt_abstime _last_offboard_pub{0};
	hrt_abstime _last_traj_pub{0};
	blf::Output _out{};

	perf_counter_t _loop_perf;
	perf_counter_t _dt_skip_perf;

	DEFINE_PARAMETERS(
		(ParamFloat<px4::params::BLF_K_X>) _param_k_x,
		(ParamFloat<px4::params::BLF_K_Y>) _param_k_y,
		(ParamFloat<px4::params::BLF_K_Z>) _param_k_z,
		(ParamFloat<px4::params::BLF_SIG_X>) _param_sig_x,
		(ParamFloat<px4::params::BLF_SIG_Y>) _param_sig_y,
		(ParamFloat<px4::params::BLF_SIG_Z>) _param_sig_z,
		(ParamFloat<px4::params::BLF_KAP_R>) _param_kap_r,
		(ParamFloat<px4::params::BLF_KAP_P>) _param_kap_p,
		(ParamFloat<px4::params::BLF_KAP_Y>) _param_kap_y,
		(ParamFloat<px4::params::BLF_MU_R>) _param_mu_r,
		(ParamFloat<px4::params::BLF_MU_P>) _param_mu_p,
		(ParamFloat<px4::params::BLF_MU_Y>) _param_mu_y,
		(ParamFloat<px4::params::BLF_LP_X>) _param_lp_x,
		(ParamFloat<px4::params::BLF_LP_Y>) _param_lp_y,
		(ParamFloat<px4::params::BLF_LP_Z>) _param_lp_z,
		(ParamFloat<px4::params::BLF_MV_X>) _param_mv_x,
		(ParamFloat<px4::params::BLF_MV_Y>) _param_mv_y,
		(ParamFloat<px4::params::BLF_MV_Z>) _param_mv_z,
		(ParamFloat<px4::params::BLF_LT_R>) _param_lt_r,
		(ParamFloat<px4::params::BLF_LT_P>) _param_lt_p,
		(ParamFloat<px4::params::BLF_LT_Y>) _param_lt_y,
		(ParamFloat<px4::params::BLF_WF>) _param_wf,
		(ParamFloat<px4::params::BLF_WF_YAW>) _param_wf_yaw,
		(ParamFloat<px4::params::BLF_FLT_VMAX>) _param_flt_vmax,
		(ParamFloat<px4::params::BLF_FLT_AMAX_RP>) _param_flt_amax_rp,
		(ParamFloat<px4::params::BLF_FLT_AMAX_Y>) _param_flt_amax_y,
		(ParamFloat<px4::params::BLF_EPS_A>) _param_eps_a,
		(ParamFloat<px4::params::BLF_EPS_B>) _param_eps_b,
		(ParamFloat<px4::params::BLF_A1>) _param_a1,
		(ParamFloat<px4::params::BLF_A2>) _param_a2,
		(ParamFloat<px4::params::BLF_A3>) _param_a3,
		(ParamFloat<px4::params::BLF_B1>) _param_b1,
		(ParamFloat<px4::params::BLF_B2>) _param_b2,
		(ParamFloat<px4::params::BLF_B3>) _param_b3,
		(ParamFloat<px4::params::BLF_TAU_MOT>) _param_tau_mot,
		(ParamFloat<px4::params::BLF_TAU_MOT_Y>) _param_tau_mot_y,
		(ParamInt<px4::params::BLF_OBS_ALLOC>) _param_obs_alloc,
		(ParamInt<px4::params::BLF_EXACT_MAP>) _param_exact_map,
		(ParamInt<px4::params::BLF_TILT_MEASYAW>) _param_tilt_meas_yaw,
		(ParamFloat<px4::params::BLF_TILT_YAW_TC>) _param_tilt_yaw_tc,
		(ParamInt<px4::params::BLF_SAFE_EXT>) _param_safe_ext,
		(ParamFloat<px4::params::BLF_SAFE_RHO>) _param_safe_rho,
		(ParamInt<px4::params::BLF_XI_BARRIER>) _param_xi_barrier,
		(ParamFloat<px4::params::BLF_B_X>) _param_b_x,
		(ParamFloat<px4::params::BLF_B_Y>) _param_b_y,
		(ParamFloat<px4::params::BLF_B_Z>) _param_b_z,
		(ParamFloat<px4::params::BLF_GAM_X>) _param_gam_x,
		(ParamFloat<px4::params::BLF_GAM_Y>) _param_gam_y,
		(ParamFloat<px4::params::BLF_GAM_Z>) _param_gam_z,
		(ParamFloat<px4::params::BLF_SIGB_X>) _param_sigb_x,
		(ParamFloat<px4::params::BLF_SIGB_Y>) _param_sigb_y,
		(ParamFloat<px4::params::BLF_SIGB_Z>) _param_sigb_z,
		(ParamInt<px4::params::BLF_EXMAP_F>) _param_exmap_f,
		(ParamInt<px4::params::BLF_COMP>) _param_comp,
		(ParamInt<px4::params::BLF_COMP_MASK>) _param_comp_mask,
		(ParamInt<px4::params::BLF_OF>) _param_of,
		(ParamFloat<px4::params::BLF_DSAT>) _param_dsat,
		(ParamFloat<px4::params::BLF_TILT_MAX>) _param_tilt_max,
		(ParamFloat<px4::params::BLF_U3_MIN>) _param_u3_min,
		(ParamFloat<px4::params::BLF_T_MAX>) _param_t_max,
		(ParamInt<px4::params::BLF_SAT_VPRIO>) _param_sat_vprio,
		(ParamInt<px4::params::BLF_PPRED>) _param_ppred,
		(ParamFloat<px4::params::BLF_MASS>) _param_mass,
		(ParamFloat<px4::params::BLF_JXX>) _param_jxx,
		(ParamFloat<px4::params::BLF_JYY>) _param_jyy,
		(ParamFloat<px4::params::BLF_JZZ>) _param_jzz,
		(ParamFloat<px4::params::BLF_FMAX>) _param_fmax,
		(ParamFloat<px4::params::BLF_TQMAX_X>) _param_tqmax_x,
		(ParamFloat<px4::params::BLF_TQMAX_Y>) _param_tqmax_y,
		(ParamFloat<px4::params::BLF_TQMAX_Z>) _param_tqmax_z,
		(ParamFloat<px4::params::BLF_PSI_D>) _param_psi_d,
		(ParamInt<px4::params::BLF_CMD>) _param_cmd,
		(ParamInt<px4::params::BLF_PX4>) _param_px4,
		(ParamInt<px4::params::BLF_SCEN>) _param_scen,
		(ParamFloat<px4::params::BLF_DIST_SCALE>) _param_dist_scale,
		(ParamFloat<px4::params::BLF_S1_T>) _param_s1_t,
		(ParamFloat<px4::params::BLF_S1_BRK>) _param_s1_brk,
		(ParamFloat<px4::params::BLF_S1_ZOFF>) _param_s1_zoff,
		(ParamFloat<px4::params::BLF_TKO_ALT>) _param_tko_alt,
		(ParamFloat<px4::params::BLF_TKO_T>) _param_tko_t,
		(ParamFloat<px4::params::BLF_LND_VEL>) _param_lnd_vel,
		(ParamInt<px4::params::BLF_STEP_AX>) _param_step_ax,
		(ParamFloat<px4::params::BLF_STEP_AMP>) _param_step_amp,
		(ParamFloat<px4::params::BLF_STEP_T>) _param_step_t,
		(ParamInt<px4::params::BLF_WIND_EN>) _param_wind_en,
		(ParamFloat<px4::params::BLF_WIND_SPD>) _param_wind_spd,
		(ParamFloat<px4::params::BLF_WIND_DIR>) _param_wind_dir,
		(ParamInt<px4::params::BLF_WIND_GUST>) _param_wind_gust,
		(ParamFloat<px4::params::BLF_WIND_TC>) _param_wind_tc,
		(ParamFloat<px4::params::BLF_WIND_GAMP>) _param_wind_gamp
	)
};
