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

#include "BlfControl.hpp"

#include <lib/parameters/param.h>
#include <mathlib/mathlib.h>
#include <px4_platform_common/log.h>

using blf::Vec3;
using matrix::Vector3f;

static constexpr double kPi = 3.14159265358979323846;
static constexpr double kAirborneHeight = 0.05;    ///< height above the arming point that ends the ground phase [m]
static constexpr double kLandHoldHeight = 0.10;    ///< disturbance estimates held below this height when landing [m]
static constexpr double kLandBelowGround = 0.3;    ///< landing reference ends this far below the arming point [m]
static constexpr double kTouchdownRampTime = 1.0;  ///< thrust ramp-down after touchdown [s]
static constexpr double kLandVelRamp = 1.0;        ///< landing speed ramp [s]
static constexpr double kDistTaper = 1.0;          ///< disturbance taper after the S1 duration [s]
static constexpr double kPaperMass = 4.34;         ///< mass of the paper vehicle (Dv of the paper in newtons) [kg]

BlfControl::BlfControl() :
	ModuleParams(nullptr),
	WorkItem(MODULE_NAME, px4::wq_configurations::rate_ctrl),
	_loop_perf(perf_alloc(PC_ELAPSED, MODULE_NAME": cycle")),
	_dt_skip_perf(perf_alloc(PC_COUNT, MODULE_NAME": repeated sample"))
{
	parametersUpdated();
	// flying controller, fixed at start (BLF_PX4 requires a reboot)
	_px4 = _param_px4.get() == 1;

	if (!_px4) {
		_vehicle_thrust_setpoint_pub.advertise();
		_vehicle_torque_setpoint_pub.advertise();
	}

	_blf_debug_pub.advertise();
	_blf_wrench_pub.advertise();
	setCommand(0);
}

BlfControl::~BlfControl()
{
	perf_free(_loop_perf);
	perf_free(_dt_skip_perf);
}

bool BlfControl::init()
{
	if (!_vehicle_attitude_sub.registerCallback()) {
		PX4_ERR("callback registration failed");
		return false;
	}

	return true;
}

// ------------------------------------------------------------------------------------------------ parameters

void BlfControl::parametersUpdated()
{
	blf::Params P;
	P.m = double(_param_mass.get());
	P.J = Vec3(double(_param_jxx.get()), double(_param_jyy.get()), double(_param_jzz.get()));
	P.g = 9.80665; // CONSTANTS_ONE_G (in double precision, as the Gazebo world)
	P.lp = Vec3(double(_param_lp_x.get()), double(_param_lp_y.get()), double(_param_lp_z.get()));
	P.mv = Vec3(double(_param_mv_x.get()), double(_param_mv_y.get()), double(_param_mv_z.get()));
	P.lT = Vec3(double(_param_lt_r.get()), double(_param_lt_p.get()), double(_param_lt_y.get()));
	P.k = Vec3(double(_param_k_x.get()), double(_param_k_y.get()), double(_param_k_z.get()));
	P.sigma = Vec3(double(_param_sig_x.get()), double(_param_sig_y.get()), double(_param_sig_z.get()));
	P.kap = Vec3(double(_param_kap_r.get()), double(_param_kap_p.get()), double(_param_kap_y.get()));
	P.mu = Vec3(double(_param_mu_r.get()), double(_param_mu_p.get()), double(_param_mu_y.get()));
	P.wf = double(_param_wf.get());
	P.wf_yaw = (double(_param_wf_yaw.get()) > 0.0) ? double(_param_wf_yaw.get()) : double(_param_wf.get());
	P.flt_vmax = double(_param_flt_vmax.get());
	P.flt_amax = Vec3(double(_param_flt_amax_rp.get()), double(_param_flt_amax_rp.get()), double(_param_flt_amax_y.get()));
	P.eps_a = double(_param_eps_a.get());
	P.eps_b = double(_param_eps_b.get());
	P.abar = Vec3(double(_param_a1.get()), double(_param_a2.get()), double(_param_a3.get()));
	P.bbar = Vec3(double(_param_b1.get()), double(_param_b2.get()), double(_param_b3.get()));
	P.D_sat = double(_param_dsat.get());
	P.tilt_max = math::radians(double(_param_tilt_max.get()));
	P.u3_max = -double(_param_u3_min.get());
	P.T_max = (double(_param_t_max.get()) > 0.0) ? math::min(double(_param_t_max.get()), double(_param_fmax.get())) : double(_param_fmax.get());
	P.sat_vprio = _param_sat_vprio.get() == 1;
	P.p_pred = _param_ppred.get() == 1;
	P.tau_mot = double(_param_tau_mot.get());
	P.tau_mot_yaw = double(_param_tau_mot_y.get());
	P.exact_map = _param_exact_map.get() == 1;
	P.tilt_meas_yaw = (int)_param_tilt_meas_yaw.get();
	P.tilt_yaw_tc = double(_param_tilt_yaw_tc.get());
	P.safe_ext = _param_safe_ext.get() == 1;
	P.safe_rho = double(_param_safe_rho.get());
	P.xi_barrier = _param_xi_barrier.get() == 1;
	P.b = Vec3(double(_param_b_x.get()), double(_param_b_y.get()), double(_param_b_z.get()));
	P.gam = Vec3(double(_param_gam_x.get()), double(_param_gam_y.get()), double(_param_gam_z.get()));
	P.sigb = Vec3(double(_param_sigb_x.get()), double(_param_sigb_y.get()), double(_param_sigb_z.get()));
	P.exmap_f = _param_exmap_f.get() == 1;
	P.comp = _param_comp.get() == 1;
	P.comp_pos = (_param_comp_mask.get() & 1) != 0;
	P.comp_att[0] = (_param_comp_mask.get() & 2) != 0;
	P.comp_att[1] = (_param_comp_mask.get() & 4) != 0;
	P.comp_att[2] = (_param_comp_mask.get() & 8) != 0;
	P.of = _param_of.get() == 1;
	P.psi_d = math::radians(double(_param_psi_d.get()));

	_params_valid = _ctl.setParams(P);

	if (_params_valid) {
		_P = P;

	} else {
		PX4_ERR("invalid parameters (observer polynomial not Hurwitz or non-positive bound/constant)");
	}

	readRotorGeometry();
}

void BlfControl::readRotorGeometry()
{
	// rotor thrust/moment per unit rotor command, as the control allocator effectiveness (CA_ROTOR*):
	// F = CT a, M = CT (r x a) - CT KM a  (a: normalized axis, body FRD)
	int32_t count = 0;
	param_get(param_find("CA_ROTOR_COUNT"), &count);
	_num_rotors = math::constrain((int)count, 0, kMaxRotors);

	for (int i = 0; i < _num_rotors; i++) {
		char name[20];
		auto get = [&](const char *suffix, float def) {
			snprintf(name, sizeof(name), "CA_ROTOR%d_%s", i, suffix);
			float v = def;
			const param_t h = param_find(name);

			if (h != PARAM_INVALID) {
				param_get(h, &v);
			}

			return (double)v;
		};
		const Vec3 r(get("PX", 0.f), get("PY", 0.f), get("PZ", 0.f));
		Vec3 a(get("AX", 0.f), get("AY", 0.f), get("AZ", -1.f));
		const double n = a.norm();
		a = (n > 1e-6) ? Vec3(a / n) : Vec3(0.0, 0.0, -1.0);
		const double ct = get("CT", 6.5f);
		const double km = get("KM", 0.05f);
		_rotor_thrust_z[i] = ct * a(2);
		_rotor_moment[i] = r.cross(a) * ct - a * (ct * km);
	}
}

void BlfControl::setCommand(int32_t cmd)
{
	if (_param_cmd.get() != cmd) {
		_param_cmd.set(cmd);
		_param_cmd.commit_no_notification();
	}

	_last_cmd = cmd;
}

// ------------------------------------------------------------------------------------------------ references

void BlfControl::Quintic::set(const Vec3 &p0, const Vec3 &v0, const Vec3 &a0, const Vec3 &pT, double T_)
{
	T = T_;
	const Vec3 dp = pT - p0 - v0 * T - a0 * (0.5 * T * T);
	const Vec3 dv = -v0 - a0 * T;
	const Vec3 da = -a0;
	c[0] = p0;
	c[1] = v0;
	c[2] = a0 * 0.5;
	c[3] = (dp * 20.0 - dv * (8.0 * T) + da * (T * T)) / (2.0 * T * T * T);
	c[4] = (dp * -30.0 + dv * (14.0 * T) - da * (2.0 * T * T)) / (2.0 * T * T * T * T);
	c[5] = (dp * 12.0 - dv * (6.0 * T) + da * (T * T)) / (2.0 * T * T * T * T * T);
}

void BlfControl::Quintic::eval(double s, Vec3 &p, Vec3 &v, Vec3 &a) const
{
	s = math::constrain(s, 0.0, T);
	p = c[0] + (c[1] + (c[2] + (c[3] + (c[4] + c[5] * s) * s) * s) * s) * s;
	v = c[1] + (c[2] * 2.0 + (c[3] * 3.0 + (c[4] * 4.0 + c[5] * (5.0 * s)) * s) * s) * s;
	a = c[2] * 2.0 + (c[3] * 6.0 + (c[4] * 12.0 + c[5] * (20.0 * s)) * s) * s;
}

void BlfControl::scenarioReference(double t, Vec3 &p, Vec3 &v, Vec3 &a)
{
	// S1 (helix scenario of the paper): p_d = H + (0.4 t, 0.4 sin(pi t), -0.6 cos(pi t)) (+ BLF_S1_ZOFF), then a quintic
	// braking to rest in BLF_S1_BRK, then hold
	const double T1 = double(_param_s1_t.get());
	const double zoff = double(_param_s1_zoff.get());
	auto helix = [&](double s, Vec3 & ph, Vec3 & vh, Vec3 & ah) {
		ph = _p_hover + Vec3(0.4 * s, 0.4 * sin(kPi * s), -0.6 * cos(kPi * s) + zoff);
		vh = Vec3(0.4, 0.4 * kPi * cos(kPi * s), 0.6 * kPi * sin(kPi * s));
		ah = Vec3(0.0, -0.4 * kPi * kPi * sin(kPi * s), 0.6 * kPi * kPi * cos(kPi * s));
	};

	if (t <= T1) {
		helix(t, p, v, a);
		return;
	}

	if (!_brake_set) {
		Vec3 p1, v1, a1;
		helix(T1, p1, v1, a1);
		// quintic to rest: horizontally half of the travel at the final speed, vertically back to the
		// hover altitude (the helix ends 0.6 m above H with a downward acceleration)
		const double Tb = double(_param_s1_brk.get());
		Vec3 pT = p1 + v1 * (0.5 * Tb);
		pT(2) = _p_hover(2);
		_brake.set(p1, v1, a1, pT, Tb);
		_brake_set = true;
	}

	_brake.eval(t - T1, p, v, a);
}

void BlfControl::computeDisturbance(double t, Vec3 &Dv, Vec3 &DU) const
{
	// paper disturbances (fastsim.dist): Dv in newtons of the 4.34 kg vehicle -> same accelerations,
	// DU angular accelerations; scaled by BLF_DIST_SCALE, tapered to zero after the S1 duration
	Dv.zero();
	DU.zero();
	const int32_t scen = _param_scen.get();

	if (!_scenario_running || (scen != 1 && scen != 2) || t < 0.0) {
		return;
	}

	const double T1 = double(_param_s1_t.get());
	double w = double(_param_dist_scale.get());

	if (t > T1) {
		const double s = (t - T1) / kDistTaper;
		w *= (s < 1.0) ? 0.5 * (1.0 + cos(kPi * s)) : 0.0;
	}

	const double r = 3.0 * t + 3.15 * kPi;
	const double d2 = exp(-(t - 3.51) * (t - 3.51) / (2.0 * 0.4 * 0.4)) * 40.0 * cos(r)
			  / sqrt(0.09 * 0.09 * sin(r) * sin(r) + cos(r) * cos(r));
	Dv = Vec3(1.8 * sin(t), d2, 1.4 * cos(t)) * (w / kPaperMass);
	DU = Vec3(1.8 * cos(t), 0.5 * sin(t) + 0.5, 2.3 * sin(t)) * w;
}

blf::Vec3 BlfControl::computeWind(double t_scen, double dt)
{
	// scenario S3: mean wind (first-order response to BLF_WIND_SPD) along BLF_WIND_DIR plus, while a scenario runs,
	// the 1-cosine gust sequence (BLF_WIND_GUST 1). Used only by the simulation (wind model of the Gazebo plugin).
	const double target = double(_param_wind_spd.get());
	const double tc = math::max(double(_param_wind_tc.get()), 0.01);
	_wind_mean = target + (_wind_mean - target) * exp(-math::constrain(dt, 0.0, 0.1) / tc);
	double speed = _wind_mean;

	if (_param_wind_gust.get() == 1 && t_scen >= 0.0) {
		// amplitudes +A, -A, +A with A = BLF_WIND_GAMP (default 3 m/s)
		struct Gust { double t0, d, sign; };
		static constexpr Gust gusts[] {{1.0, 1.0, 1.0}, {2.5, 1.0, -1.0}, {4.0, 0.5, 1.0}};
		const double A = double(_param_wind_gamp.get());

		for (const Gust &g : gusts) {
			if (t_scen >= g.t0 && t_scen <= g.t0 + g.d) {
				speed += 0.5 * g.sign * A * (1.0 - cos(2.0 * kPi * (t_scen - g.t0) / g.d));
			}
		}
	}

	const double chi = math::radians(double(_param_wind_dir.get()));
	return Vec3(cos(chi), sin(chi), 0.0) * speed;
}

double BlfControl::stepSignal(hrt_abstime now) const
{
	// doublet: +A during BLF_STEP_T, -A during BLF_STEP_T, then 0
	if (!_step_running) {
		return 0.0;
	}

	const double t = secondsSince(_t_step_start, now);
	const double T = double(_param_step_t.get());
	const double A = double(_param_step_amp.get());
	return (t < T) ? A : ((t < 2.0 * T) ? -A : 0.0);
}

// ------------------------------------------------------------------------------------------------ state machine

void BlfControl::updateStateMachine(hrt_abstime now)
{
	const bool armed_offboard = _control_mode.flag_armed && _control_mode.flag_control_offboard_enabled;

	if (!armed_offboard) {
		if (_state != State::Idle) {
			PX4_INFO("disengaged (armed: %d, offboard: %d)", _control_mode.flag_armed,
				 _control_mode.flag_control_offboard_enabled);
		}

		_state = State::Idle;
		_scenario_running = false;
		_step_running = false;
		_ctl.disengage();
		return;
	}

	const double t_state = secondsSince(_t_state_start, now);
	const double height = _p0(2) - _p_meas(2);

	switch (_state) {
	case State::Idle:
		if (_local_position_valid && _params_valid && _last_att_sample != 0) {
			_p0 = _p_meas;
			_p_hover = _p0 - Vec3(0.0, 0.0, double(_param_tko_alt.get()));
			_takeoff.set(_p0, Vec3{}, Vec3{}, _p_hover, double(_param_tko_t.get()));
			_p_d = _p0;
			_v_d.zero();
			_a_d.zero();
			_t_state_start = now;
			_scenario_running = false;
			_step_running = false;
			_brake_set = false;
			_touchdown_candidate = 0;
			_applied_valid = false;
			_have_alloc = false;
			_last_sp_sample = 0;
			setCommand(0);
			// time origin of the controller: this attitude sample
			_t0 = now;
			_ctl.reset(0.0, _p_meas, _Theta, 0.0);
			_state = State::Takeoff;
			PX4_INFO("takeoff to %.2f m", double(_param_tko_alt.get()));
		}

		break;

	case State::Takeoff: {
			_takeoff.eval(t_state, _p_d, _v_d, _a_d);

			if (t_state >= _takeoff.T) {
				_p_d = _p_hover;
				_v_d.zero();
				_a_d.zero();
				_state = State::Hover;
				PX4_INFO("hover");
			}
		}
		break;

	case State::Hover: {
			const int32_t cmd = _param_cmd.get();

			if (cmd == 1 && !_scenario_running && _param_scen.get() != 0) {
				_scenario_running = true;
				_brake_set = false;
				_t_scen_start = now;
				PX4_INFO("scenario %d started (disturbance scale %.2f)", (int)_param_scen.get(),
					 double(_param_dist_scale.get()));

			} else if (cmd == 0 && _scenario_running) {
				// scenario stopped: hover at the current reference
				_p_hover = _p_d;
				_scenario_running = false;
				PX4_INFO("scenario stopped");

			} else if (cmd == 2) {
				if (_scenario_running) {
					_p_hover = _p_d;
					_scenario_running = false;
				}

				_step_running = false;
				_land_start = _p_d;
				_t_state_start = now;
				_touchdown_candidate = 0;
				_state = State::Land;
				PX4_INFO("landing");

			} else if (cmd == 3 && !_step_running && !_scenario_running) {
				_step_running = true;
				_step_axis = _param_step_ax.get();
				_t_step_start = now;
				PX4_INFO("step test: axis %d, amplitude %.3f, %.3f s", (int)_step_axis, double(_param_step_amp.get()),
					 double(_param_step_t.get()));
			}

			if (_step_running && secondsSince(_t_step_start, now) > 2.0 * double(_param_step_t.get())) {
				_step_running = false;
				setCommand(0);
				PX4_INFO("step test done");
			}

			if (_scenario_running && _param_scen.get() == 1) {
				scenarioReference(secondsSince(_t_scen_start, now), _p_d, _v_d, _a_d);

			} else {
				_p_d = _p_hover;
				_v_d.zero();
				_a_d.zero();

				if (_step_running && _step_axis >= 4 && _step_axis <= 6) {
					_p_d(_step_axis - 4) += stepSignal(now);
				}
			}
		}
		break;

	case State::Land: {
			// vertical speed ramps to BLF_LND_VEL in kLandVelRamp, reference ends below the ground
			const double vel = double(_param_lnd_vel.get());
			const double z_end = _p0(2) + kLandBelowGround;
			const double tr = kLandVelRamp;
			double dz, vz, az;

			if (t_state < tr) {
				dz = 0.5 * vel * t_state * t_state / tr;
				vz = vel * t_state / tr;
				az = vel / tr;

			} else {
				dz = 0.5 * vel * tr + vel * (t_state - tr);
				vz = vel;
				az = 0.0;
			}

			const double z_d = _land_start(2) + dz;
			const bool at_end = z_d >= z_end;
			_p_d = Vec3(_land_start(0), _land_start(1), at_end ? z_end : z_d);
			_v_d = Vec3(0.0, 0.0, at_end ? 0.0 : vz);
			_a_d = Vec3(0.0, 0.0, at_end ? 0.0 : az);

			const bool near_ground = height < kAirborneHeight && fabs(_v_meas(2)) < 0.2;

			if (near_ground || _land_detected.ground_contact || _land_detected.maybe_landed || _land_detected.landed) {
				if (_touchdown_candidate == 0) {
					_touchdown_candidate = now;
				}

			} else {
				_touchdown_candidate = 0;
			}

			if (_touchdown_candidate != 0 && now - _touchdown_candidate > 300_ms) {
				_touchdown_T0 = _T_cmd;
				_t_state_start = now;
				_state = State::Touchdown;
				PX4_INFO("touchdown");
			}
		}
		break;

	case State::Touchdown:
		break;
	}

	_hold_d = (_state == State::Takeoff && height < kAirborneHeight)
		  || ((_state == State::Land || _state == State::Touchdown) && height < kLandHoldHeight);
}

// ------------------------------------------------------------------------------------------------ main loop

void BlfControl::Run()
{
	if (should_exit()) {
		_vehicle_attitude_sub.unregisterCallback();
		exit_and_cleanup();
		return;
	}

	perf_begin(_loop_perf);

	if (_parameter_update_sub.updated()) {
		parameter_update_s param_update;
		_parameter_update_sub.copy(&param_update);
		updateParams();
		parametersUpdated();
	}

	vehicle_attitude_s attitude;

	if (!_vehicle_attitude_sub.update(&attitude)) {
		perf_end(_loop_perf);
		return;
	}

	const hrt_abstime now = attitude.timestamp_sample;

	if (now <= _last_att_sample) {
		// repeated or out-of-order sample: nothing new to control
		perf_count(_dt_skip_perf);
		perf_end(_loop_perf);
		return;
	}

	_dt = (_last_att_sample != 0) ? (now - _last_att_sample) * 1e-6 : 0.0;
	_last_att_sample = now;
	const matrix::Eulerf eul{matrix::Quatf(attitude.q)};
	const Vec3 Theta(eul.phi(), eul.theta(), eul.psi());
	_Theta = Theta;

	_vehicle_control_mode_sub.update(&_control_mode);
	_vehicle_land_detected_sub.update(&_land_detected);
	_control_allocator_status_sub.update(&_allocator_status);

	if (_px4) {
		// S2: setpoints of the PX4 cascade, logged with the definitions of this module
		vehicle_attitude_setpoint_s attitude_setpoint;

		if (_vehicle_attitude_setpoint_sub.update(&attitude_setpoint)) {
			const matrix::Eulerf e{matrix::Quatf(attitude_setpoint.q_d)};
			_Theta_sp = Vec3(e.phi(), e.theta(), e.psi());
		}

		vehicle_thrust_setpoint_s thrust_setpoint;

		if (_vehicle_thrust_setpoint_sub.update(&thrust_setpoint)) {
			_thrust_norm = -thrust_setpoint.xyz[2];
		}

		vehicle_torque_setpoint_s torque_setpoint;

		if (_vehicle_torque_setpoint_sub.update(&torque_setpoint)) {
			_torque_norm = Vector3f(torque_setpoint.xyz);
		}
	}

	vehicle_angular_velocity_s angular_velocity;

	if (_vehicle_angular_velocity_sub.update(&angular_velocity)) {
		_omega = Vec3(angular_velocity.xyz[0], angular_velocity.xyz[1], angular_velocity.xyz[2]);
	}

	bool new_position = false;
	hrt_abstime pos_sample = 0;
	vehicle_local_position_s local_position;

	if (_vehicle_local_position_sub.update(&local_position)) {
		_local_position_valid = local_position.xy_valid && local_position.z_valid
					&& local_position.v_xy_valid && local_position.v_z_valid;

		if (local_position.timestamp_sample > _last_pos_sample) {
			_p_meas = Vec3(local_position.x, local_position.y, local_position.z);
			_v_meas = Vec3(local_position.vx, local_position.vy, local_position.vz);
			_last_pos_sample = local_position.timestamp_sample;
			pos_sample = local_position.timestamp_sample;
			new_position = true;
		}
	}

	// ---- thrust/torque applied over the previous control interval: the allocator output (actuator_motors after
	// desaturation and clipping, times the rotor effectiveness; BLF_OBS_ALLOC = 1), normally the one for the
	// previous setpoint, else the latest one, which the motors still apply; or the setpoint as sent (spec)
	_module_sat_flags = 0;
	_applied_valid = false;
	_applied_from_motors = false;
	actuator_motors_s motors;
	const bool motors_updated = _actuator_motors_sub.update(&motors);

	if (motors_updated && _num_rotors > 0) {
		double T = 0.0;
		Vec3 tau{};

		for (int i = 0; i < _num_rotors; i++) {
			const float c = PX4_ISFINITE(motors.control[i]) ? motors.control[i] : 0.f;
			T -= _rotor_thrust_z[i] * (double)c;
			tau += _rotor_moment[i] * (double)c;
		}

		_T_alloc = T;
		_tau_alloc = tau;
		_have_alloc = true;
	}

	if (_last_sp_sample != 0) {
		if (_param_obs_alloc.get() == 1 && _have_alloc) {
			_T_applied = _T_alloc;
			_tau_applied = _tau_alloc;
			_applied_from_motors = true;

		} else {
			_T_applied = (double)_thrust_norm * double(_param_fmax.get());
			_tau_applied = Vec3((double)_torque_norm(0) * double(_param_tqmax_x.get()),
					    (double)_torque_norm(1) * double(_param_tqmax_y.get()),
					    (double)_torque_norm(2) * double(_param_tqmax_z.get()));
		}

		_applied_valid = true;
	}

	if (_px4 && _have_alloc) {
		// S2: allocated thrust/torque for the log
		_T_applied = _T_alloc;
		_tau_applied = _tau_alloc;
		_applied_from_motors = true;
	}

	// ---- flight phase, reference, disturbance
	updateStateMachine(now);

	const double t_scen = _scenario_running ? secondsSince(_t_scen_start, now) : -1.0;
	computeDisturbance(t_scen, _Dv_true, _DU_true);

	blf_wrench_s wrench{};
	const Vec3 F_ext = _Dv_true * _P.m;
	const Vec3 tau_ext = _P.J.emult(_DU_true);

	_wind = computeWind(t_scen, _dt);

	for (int i = 0; i < 3; i++) {
		wrench.force_ned[i] = (float)F_ext(i);
		wrench.torque_frd[i] = (float)tau_ext(i);
		wrench.wind_ned[i] = (float)_wind(i);
	}

	wrench.wind_enabled = _param_wind_en.get() == 1;

	wrench.timestamp = hrt_absolute_time();
	_blf_wrench_pub.publish(wrench);

	// ---- control
	const bool engaged = _state != State::Idle;

	if (!_px4 && engaged && _state != State::Touchdown && _ctl.engaged()) {
		blf::Measurements m;
		m.t = (now - _t0) * 1e-6;
		m.Theta = Theta;
		m.new_position = new_position;
		m.t_position = (pos_sample > _t0) ? (pos_sample - _t0) * 1e-6 : 0.0;
		m.p = _p_meas;
		m.v = _v_meas;
		m.Upsilon = blf::eulerRates(Theta, _omega);
		m.applied_valid = _applied_valid;
		m.T_applied = _T_applied;
		m.tau_applied = _tau_applied;

		_ctl.setHoldDisturbances(_hold_d);
		const blf::Reference ref{_p_d, _v_d, _a_d};
		_out = _ctl.step(m, ref);
		_T_cmd = _out.T;
		_tau_cmd = _out.tau;

		// step test (torque/thrust doublet added to the command; seen by the observers as applied input)
		if (_step_running && _step_axis >= 0 && _step_axis <= 3) {
			const double s = stepSignal(now);

			if (_step_axis == 3) {
				_T_cmd += s;

			} else {
				_tau_cmd(_step_axis) += s;
			}
		}

	} else if (_px4 && engaged) {
		// S2: the PX4 cascade flies. Thrust/torque setpoints of mc_rate_control; errors with the definitions of
		// this module: position (EKF sample propagated to this sample with the EKF velocity) and velocity with
		// respect to the reference, attitude with respect to the attitude setpoint of mc_pos_control
		_T_cmd = double(_thrust_norm) * double(_param_fmax.get());
		_tau_cmd = Vec3(double(_torque_norm(0)) * double(_param_tqmax_x.get()),
				double(_torque_norm(1)) * double(_param_tqmax_y.get()),
				double(_torque_norm(2)) * double(_param_tqmax_z.get()));
		_out = blf::Output{};
		const double dt_pos = (now > _last_pos_sample) ? (now - _last_pos_sample) * 1e-6 : 0.0;
		_out.e_p = _p_meas + _v_meas * dt_pos - _p_d;
		_out.e_v_hat = _v_meas - _v_d;
		_out.Theta = Theta;
		_out.Theta_d = _Theta_sp;
		_out.Theta_f = _Theta_sp;
		Vec3 eta = Theta - _Theta_sp;
		eta(2) = blf::wrapPi(eta(2));
		_out.eta = eta;

	} else if (_state == State::Touchdown) {
		const double s = secondsSince(_t_state_start, now) / kTouchdownRampTime;
		_T_cmd = _touchdown_T0 * math::max(1.0 - s, 0.0);
		_tau_cmd.zero();
		_out = blf::Output{};

	} else {
		_T_cmd = 0.0;
		_tau_cmd.zero();
		_out = blf::Output{};
	}

	// ---- normalized setpoints (scripts/normalization.py): thrust first, the allocator runs on the torque
	if (_px4) {
		// S2: saturation of the PX4 setpoints (normalized limits) and of the allocator
		if (engaged) {
			_module_sat_flags |= (_thrust_norm >= 0.999f || _thrust_norm <= 0.001f) ? blf::SAT_THRUST_NORM : 0u;

			for (int i = 0; i < 3; i++) {
				_module_sat_flags |= (fabsf(_torque_norm(i)) >= 0.999f) ? (blf::SAT_TORQUE_R << i) : 0u;
			}

			if (_allocator_status.timestamp != 0) {
				_module_sat_flags |= _allocator_status.torque_setpoint_achieved ? 0u : blf::SAT_ALLOC_TAU;
				_module_sat_flags |= _allocator_status.thrust_setpoint_achieved ? 0u : blf::SAT_ALLOC_THR;
			}
		}

	} else if (engaged) {
		const double fmax = double(_param_fmax.get());
		const Vec3 tqmax(double(_param_tqmax_x.get()), double(_param_tqmax_y.get()), double(_param_tqmax_z.get()));
		const double tn = _T_cmd / fmax;
		_thrust_norm = (float)math::constrain(tn, 0.0, 1.0);
		_module_sat_flags |= (tn > 1.0 || tn < 0.0) ? blf::SAT_THRUST_NORM : 0u;

		for (int i = 0; i < 3; i++) {
			const double qn = _tau_cmd(i) / tqmax(i);
			_torque_norm(i) = (float)math::constrain(qn, -1.0, 1.0);
			_module_sat_flags |= (fabs(qn) > 1.0) ? (blf::SAT_TORQUE_R << i) : 0u;
		}

		if (_allocator_status.timestamp != 0) {
			_module_sat_flags |= _allocator_status.torque_setpoint_achieved ? 0u : blf::SAT_ALLOC_TAU;
			_module_sat_flags |= _allocator_status.thrust_setpoint_achieved ? 0u : blf::SAT_ALLOC_THR;
		}

		vehicle_thrust_setpoint_s thrust_setpoint{};
		thrust_setpoint.timestamp_sample = now;
		thrust_setpoint.xyz[2] = -_thrust_norm;
		thrust_setpoint.timestamp = hrt_absolute_time();
		_vehicle_thrust_setpoint_pub.publish(thrust_setpoint);

		vehicle_torque_setpoint_s torque_setpoint{};
		torque_setpoint.timestamp_sample = now;
		_torque_norm.copyTo(torque_setpoint.xyz);
		torque_setpoint.timestamp = hrt_absolute_time();
		_vehicle_torque_setpoint_pub.publish(torque_setpoint);
		_last_sp_sample = now;

	} else {
		_thrust_norm = 0.f;
		_torque_norm.zero();
		_last_sp_sample = 0;
		_applied_valid = false;
	}

	// ---- offboard heartbeat (thrust and torque from this module; S2: position control of the PX4 cascade)
	const hrt_abstime t_wall = hrt_absolute_time();

	if (t_wall - _last_offboard_pub > 20_ms) {
		offboard_control_mode_s ocm{};
		ocm.thrust_and_torque = !_px4;
		ocm.position = _px4;
		ocm.timestamp = t_wall;
		_offboard_control_mode_pub.publish(ocm);
		_last_offboard_pub = t_wall;
	}

	// ---- reference: for logging (every 20 ms); S2: the setpoint of mc_pos_control (every sample, the current
	// position while idle so that Offboard can be engaged on the ground)
	if (_px4 || (engaged && t_wall - _last_traj_pub >= 20_ms)) {
		trajectory_setpoint_s ts{};

		if (engaged) {
			Vector3f(_p_d(0), _p_d(1), _p_d(2)).copyTo(ts.position);
			Vector3f(_v_d(0), _v_d(1), _v_d(2)).copyTo(ts.velocity);
			Vector3f(_a_d(0), _a_d(1), _a_d(2)).copyTo(ts.acceleration);

		} else {
			Vector3f(_p_meas(0), _p_meas(1), _p_meas(2)).copyTo(ts.position);
			ts.velocity[0] = ts.velocity[1] = ts.velocity[2] = 0.f;
			ts.acceleration[0] = ts.acceleration[1] = ts.acceleration[2] = NAN;
		}

		ts.jerk[0] = ts.jerk[1] = ts.jerk[2] = NAN;
		ts.yaw = (float)(double(_param_psi_d.get()) * kPi / 180.0);
		ts.yawspeed = 0.f;
		ts.timestamp = t_wall;
		_trajectory_setpoint_pub.publish(ts);
		_last_traj_pub = t_wall;
	}

	// ---- debug / log (every sample)
	blf_debug_s dbg{};
	dbg.timestamp_sample = now;
	dbg.state = static_cast<uint8_t>(_state);
	dbg.flags = (_P.comp ? blf_debug_s::FLAG_COMP : 0) | (_P.of ? blf_debug_s::FLAG_OF : 0)
		    | (_scenario_running ? blf_debug_s::FLAG_SCENARIO : 0) | (new_position ? blf_debug_s::FLAG_NEW_POS : 0)
		    | (_hold_d ? blf_debug_s::FLAG_HOLD_D : 0) | (_applied_from_motors ? blf_debug_s::FLAG_APPLIED : 0);
	dbg.t_scen = (float)t_scen;
	dbg.dt = (float)_dt;
	dbg.dt_pos = (float)_out.T_pos_update;
	auto cp = [](const Vec3 & v, float * dst) { dst[0] = (float)v(0); dst[1] = (float)v(1); dst[2] = (float)v(2); };
	cp(_out.e_p + _p_d, dbg.p);
	cp(_p_meas, dbg.p_meas);
	cp(_v_meas, dbg.v);
	cp(_p_d, dbg.p_d);
	cp(_v_d, dbg.v_d);
	cp(_a_d, dbg.a_d);
	cp(_out.e_p, dbg.e_p);
	cp(_v_meas - _v_d, dbg.e_v);
	cp(_out.e_v_hat, dbg.e_v_hat);
	cp(_out.alpha, dbg.alpha);
	cp(_out.alpha_dot, dbg.alpha_dot);
	cp(_out.xi_hat, dbg.xi_hat);
	cp(_out.u, dbg.u);
	dbg.thrust = (float)_T_cmd;
	cp(_tau_cmd, dbg.tau);
	cp(_out.Theta, dbg.theta);
	cp(_out.Theta_d, dbg.theta_d);
	cp(_out.Theta_f, dbg.theta_f);
	cp(_out.dTheta_f, dbg.dtheta_f);
	cp(_out.ddTheta_f, dbg.ddtheta_f);
	cp(_out.eta, dbg.e_theta);
	cp(_out.beta, dbg.beta);
	cp(_out.zeta_hat, dbg.zeta_hat);
	cp(blf::eulerRates(Theta, _omega), dbg.upsilon);
	cp(_out.p_hat, dbg.p_hat);
	cp(_out.v_hat, dbg.v_hat);
	cp(_out.Dv_hat, dbg.dv_hat);
	cp(_out.Theta_hat, dbg.theta_hat);
	cp(_out.Upsilon_hat, dbg.upsilon_hat);
	cp(_out.DU_hat, dbg.du_hat);
	dbg.thrust_model = (float)_out.T_model;
	cp(_out.tau_model, dbg.tau_model);
	dbg.thrust_applied = (float)_T_applied;
	cp(_tau_applied, dbg.tau_applied);
	dbg.thrust_norm = _thrust_norm;
	_torque_norm.copyTo(dbg.torque_norm);
	cp(_Dv_true, dbg.dv_true);
	cp(_DU_true, dbg.du_true);
	dbg.sat_flags = _out.sat_flags | _module_sat_flags;
	dbg.timestamp = hrt_absolute_time();
	_blf_debug_pub.publish(dbg);

	perf_end(_loop_perf);
}

// ------------------------------------------------------------------------------------------------ module boilerplate

int BlfControl::task_spawn(int argc, char *argv[])
{
	BlfControl *instance = new BlfControl();

	if (instance) {
		_object.store(instance);
		_task_id = task_id_is_work_queue;

		if (instance->init()) {
			return PX4_OK;
		}

	} else {
		PX4_ERR("alloc failed");
	}

	delete instance;
	_object.store(nullptr);
	_task_id = -1;

	return PX4_ERROR;
}

int BlfControl::print_status()
{
	static constexpr const char *state_names[] = {"idle", "takeoff", "hover", "land", "touchdown"};
	PX4_INFO("state: %s, compensation: %s, output feedback: %s, scenario: %s, params %s",
		 state_names[static_cast<int>(_state)], _P.comp ? "on" : "off", _P.of ? "on" : "off",
		 _scenario_running ? "running" : "off", _params_valid ? "valid" : "INVALID");
	PX4_INFO("Dv_hat: [%.3f %.3f %.3f] m/s^2, DU_hat: [%.3f %.3f %.3f] rad/s^2",
		 _out.Dv_hat(0), _out.Dv_hat(1), _out.Dv_hat(2), _out.DU_hat(0), _out.DU_hat(1), _out.DU_hat(2));
	PX4_INFO("T: %.3f N (norm %.3f), tau: [%.4f %.4f %.4f] N m, applied T %.3f N", _T_cmd, (double)_thrust_norm,
		 _tau_cmd(0), _tau_cmd(1), _tau_cmd(2), _T_applied);
	PX4_INFO("e_p: [%.3f %.3f %.3f] m, e_Theta: [%.3f %.3f %.3f] rad, dt %.4f s", _out.e_p(0), _out.e_p(1),
		 _out.e_p(2), _out.eta(0), _out.eta(1), _out.eta(2), _dt);
	PX4_INFO("rotors from CA_ROTOR*: %d", _num_rotors);
	perf_print_counter(_loop_perf);
	perf_print_counter(_dt_skip_perf);
	return 0;
}

int BlfControl::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int BlfControl::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Robust output-feedback control with predefined state boundaries for multirotors
(barrier Lyapunov functions + extended high-gain observers). Replaces
mc_pos_control, mc_att_control, mc_rate_control and flight_mode_manager; runs on
every vehicle_attitude sample and publishes normalized thrust and torque setpoints
to the control allocator while the vehicle is armed in Offboard mode
(thrust_and_torque), takeoff and landing included.

Flight commands: BLF_CMD (0 hover, 1 start scenario, 2 land, 3 step test).
BLF_COMP switches the disturbance compensation, BLF_OF output/state feedback.
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("blf_control", "controller");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int blf_control_main(int argc, char *argv[])
{
	return BlfControl::main(argc, argv);
}
