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
 * @file BlfCore.hpp
 *
 * Algorithm of blf_control, independent of uORB so that the same code runs in
 * PX4 and in the host simulator (tests against the Python reference):
 *
 *  - position law with barrier Lyapunov functions (predefined bounds lp, mv; or lp and the bound b of
 *    xi = e_v - alpha, Params::xi_barrier), optionally with a safe extension outside the constraint set
 *    (Params::safe_ext),
 *  - allocation T = m |u|, R_d(u, x_d) and Theta_d (ZYX),
 *  - second-order command filter for Theta_d and its derivatives,
 *  - attitude law with barrier Lyapunov functions (bound lT),
 *  - discrete predictor-corrector extended high-gain observers (EHGO) for
 *    position (p -> v, Dv) and attitude (Theta -> Upsilon, DU),
 *  - first-order motor model of the applied thrust/torque seen by the observers.
 *
 * Conventions: inertial NED (e_z down), body FRD, Theta = (phi, theta, psi) ZYX,
 * Upsilon = dTheta/dt (Euler-angle rates), model
 *   dv/dt = g e_z - (T/m) R(Theta) e_z + Dv,  dUpsilon/dt = f(Upsilon) + J^-1 tau + DU.
 * All computations in double precision.
 */

#pragma once

#include <matrix/math.hpp>

#include <cmath>
#include <cstdint>

namespace blf
{

using Vec3 = matrix::Vector3d;
using Dcm = matrix::Dcmd;

/** saturation / safeguard flags (Output::sat_flags) */
enum SatFlag : uint32_t {
	SAT_EPS_X      = 1u << 0,  ///< |e_p| >= 0.995 lp (paper law: clamped in the barrier terms)
	SAT_EPS_Y      = 1u << 1,
	SAT_EPS_Z      = 1u << 2,
	SAT_EV_X       = 1u << 3,  ///< |e_v_hat| >= 0.995 mv (paper law: clamped); xi_barrier: |xi_hat| >= 0.995 b
	SAT_EV_Y       = 1u << 4,
	SAT_EV_Z       = 1u << 5,
	SAT_ETA_R      = 1u << 6,  ///< e_Theta clamped to 0.995 lT
	SAT_ETA_P      = 1u << 7,
	SAT_ETA_Y      = 1u << 8,
	SAT_DV_X       = 1u << 9,  ///< Dv_hat clipped to +-D_sat
	SAT_DV_Y       = 1u << 10,
	SAT_DV_Z       = 1u << 11,
	SAT_DU_R       = 1u << 12, ///< DU_hat clipped to +-D_sat
	SAT_DU_P       = 1u << 13,
	SAT_DU_Y       = 1u << 14,
	SAT_U3         = 1u << 15, ///< u_3 <= u3_max
	SAT_TILT       = 1u << 16, ///< tilt of u limited
	SAT_TMAX       = 1u << 17, ///< T = m |u| limited to T_max
	// set by the PX4 module
	SAT_THRUST_NORM = 1u << 18, ///< normalized thrust clipped to [0, 1]
	SAT_TORQUE_R   = 1u << 19, ///< normalized torque clipped to [-1, 1]
	SAT_TORQUE_P   = 1u << 20,
	SAT_TORQUE_Y   = 1u << 21,
	SAT_ALLOC_TAU  = 1u << 22, ///< control allocator could not produce the torque setpoint
	SAT_ALLOC_THR  = 1u << 23, ///< control allocator could not produce the thrust setpoint
};

struct Params {
	// vehicle model used by the controller
	double m{2.06431};                          ///< mass [kg]
	Vec3 J{0.02384, 0.02394, 0.04400};          ///< principal inertia [kg m^2]
	double g{9.80665};                          ///< gravity [m/s^2]

	// predefined bounds (paper)
	Vec3 lp{0.097, 1.746, 1.746};               ///< position error bound [m]
	Vec3 mv{0.485, 1.455, 1.164};               ///< velocity error bound [m/s]
	Vec3 lT{1.4, 1.4, 2.1};                     ///< attitude error bound [rad]

	// gains
	Vec3 k{540.0, 1.3, 1.05};
	Vec3 sigma{2.7, 12.0, 7.7};
	Vec3 kap{0.9, 45.0, 1.1};
	Vec3 mu{14.5, 7.8, 6.4};
	double wf{60.0};                            ///< command filter natural frequency (roll, pitch) [rad/s]
	double wf_yaw{60.0};                        ///< command filter natural frequency (yaw) [rad/s] (spec: = wf)
	// optional rate/acceleration limits of the command filter (fastsim.py form; 0 = off, spec linear filter):
	//   v_c = sat(wf/2 (Theta_d - Theta_f), vmax),  ddTheta_f = sat(2 wf (v_c - dTheta_f), amax)
	double flt_vmax{0.0};                       ///< [rad/s]
	Vec3 flt_amax{0.0, 0.0, 0.0};               ///< per axis [rad/s^2]

	// observers
	double eps_a{0.03};                         ///< position EHGO time scale [s]
	double eps_b{0.008};                        ///< attitude EHGO time scale [s]
	Vec3 abar{21.0, 146.0, 336.0};
	Vec3 bbar{12.0, 47.0, 60.0};

	// saturations (protection against observer peaking)
	double D_sat{60.0};                         ///< |Dv_hat|, |DU_hat| clip
	double tilt_max{1.2217304763960306};        ///< maximum tilt of u [rad] (70 deg)
	double u3_max{-1.0};                        ///< u_3 <= u3_max [m/s^2]
	double T_max{250.0};                        ///< maximum thrust [N]
	bool sat_vprio{false};                      ///< T <= T_max by reducing the horizontal part of u first (false: scale u)
	bool p_pred{false};                         ///< between position samples use p_sample + int v_hat dt (false: held sample)
	double clamp_ratio{0.995};                  ///< errors clamped to this fraction of the bounds in the barrier terms
	bool safe_ext{false};                       ///< safe extension of the position law outside the set (no clamping):
	                                            ///< C1 linear continuation of eps/(lp^2 - eps^2) and e_v/(mv^2 - e_v^2)
	                                            ///< beyond safe_rho of the bounds, and of alpha beyond
	                                            ///< min(safe_rho, 1/sqrt(3)) lp (where d alpha/d eps = 0: alpha held at
	                                            ///< its extremum), alpha_dot = (d alpha/d e_p) e_v consistent with it;
	                                            ///< false: paper law with the errors clamped to clamp_ratio of the bounds
	double safe_rho{0.9};                       ///< threshold of the safe extension (fraction of the bounds)
	bool xi_barrier{false};                     ///< position law with the barrier on xi = e_v - alpha (bound b):
	                                            ///< u = ... - xi (sigma + sigb xi^2 / (b^2 - xi^2)) - gam (b^2 - xi^2) eps / (lp^2 - eps^2), no e_v
	                                            ///< barrier, no alpha/2 (false: paper law with the e_v barrier on mv)
	Vec3 b{1.0, 1.0, 1.0};                      ///< bound of xi with xi_barrier [m/s]
	Vec3 gam{1.0, 1.0, 1.0};                    ///< weight of the position term with xi_barrier:
	                                            ///< - gam (b^2 - xi^2) eps / (lp^2 - eps^2), V1 = sum gam/2 log(lp^2/(lp^2 - eps^2))
	Vec3 sigb{0.0, 0.0, 0.0};                   ///< barrier part of the xi damping with xi_barrier (>= 0, 0: linear -sigma xi)
	bool exmap_f{false};                        ///< exact_map: keep -f(Upsilon) in nu (legacy; the exact map already
	                                            ///< cancels the gyroscopic terms, false: nu without f)

	// applied-input model seen by the observers
	double tau_mot{0.025};                      ///< motor time constant [s] (0: paper exact)
	double tau_mot_yaw{-1.0};                   ///< yaw-torque time constant [s] (< 0: tau_mot)

	bool exact_map{false};                      ///< torque from the desired Euler acceleration nu through the exact
	                                            ///< rigid-body map, observer with the same model (false: tau = J nu, paper)
	bool comp{true};                            ///< disturbance compensation (false: Dv_hat = DU_hat = 0 in the laws)
	bool comp_pos{true};                        ///< with comp: use Dv_hat (diagnostics; spec: all)
	bool comp_att[3] {true, true, true};        ///< with comp: use DU_hat per axis (diagnostics; spec: all)
	bool of{true};                              ///< output feedback (false: state feedback with v and Upsilon measured)
	double psi_d{0.0};                          ///< heading of x_d = (cos psi_d, sin psi_d, 0) [rad] (spec: 0)
	int tilt_meas_yaw{0};                       ///< roll/pitch setpoints at the MEASURED heading psi, psi_d tracked
	                                            ///< separately by the yaw loop: 1 supplementary Sec. II construction
	                                            ///< with x_c = (cos psi, sin psi, 0); 2 exact ZYX inversion
	                                            ///< R(phi_d, theta_d, psi) e3 = Rd3; 0 construction with x_d (paper)
	double tilt_yaw_tc{0.0};                    ///< tilt_meas_yaw: time constant of the first-order low-pass of the
	                                            ///< measured heading used for roll/pitch [s] (0: raw heading)
};

/** f(Upsilon) of the model (paper eq. (2)), with (p, q, r) = Upsilon */
inline Vec3 fUpsilon(const Vec3 &U, const Vec3 &J)
{
	return Vec3(U(1) * U(2) * (J(1) - J(2)) / J(0),
		    U(0) * U(2) * (J(2) - J(0)) / J(1),
		    U(0) * U(1) * (J(0) - J(1)) / J(2));
}

/** R(Theta), ZYX Euler angles, body -> inertial */
Dcm rotZYX(const Vec3 &th);

/** Euler-angle rates (ZYX) from body rates: Upsilon = W(Theta)^-1 omega */
Vec3 eulerRates(const Vec3 &th, const Vec3 &omega);

/** body rates from Euler-angle rates (ZYX): omega = W(Theta) Upsilon */
Vec3 bodyRates(const Vec3 &th, const Vec3 &U);

/** dW/dt (Theta, Upsilon) Upsilon */
Vec3 wdotTimesU(const Vec3 &th, const Vec3 &U);

/**
 * Exact map from a desired Euler-angle acceleration nu to the body torque:
 * tau = J (W(Theta) nu + dW/dt Upsilon) + omega x J omega,  omega = W(Theta) Upsilon.
 */
Vec3 torqueFromEulerAccel(const Vec3 &nu, const Vec3 &th, const Vec3 &U, const Vec3 &J);

/** inverse of torqueFromEulerAccel: Euler-angle acceleration produced by the body torque tau */
Vec3 eulerAccelFromTorque(const Vec3 &tau, const Vec3 &th, const Vec3 &U, const Vec3 &J);

/** wrap an angle to (-pi, pi] */
double wrapPi(double a);

/** barrier term x / (l^2 - x^2) for |x| <= rho l, its C1 linear continuation (tangent at rho l) beyond */
double barrierExt(double x, double l, double rho);

/**
 * virtual control alpha = -k (l^2 - x^2) x and d alpha/dx for |x| <= xa, C1 linear continuation (tangent at xa)
 * beyond; for xa <= l/sqrt(3) the slope beyond xa is <= 0 (zero at l/sqrt(3)).
 */
void virtualControlExt(double x, double l, double k, double xa, double &alpha, double &dalpha);

/**
 * barrier factor b^2 - x^2 of the xi law for |x| <= rho b; beyond, the C1 positive continuation
 * f0^2 / (f0 + 2 rho b (|x| - rho b)), f0 = (1 - rho^2) b^2 (decays to 0, never changes sign)
 */
double xiFactorExt(double x, double b, double rho);

/**
 * Discrete predictor-corrector extended high-gain observer for three decoupled
 * chains y'' = w + d (d constant in the predictor):
 *   z- = Phi z + Gam w,  z = z- + L (y - z-[0]),  z = (y_hat, ydot_hat, d_hat),
 *   Phi = [[1, T, T^2/2], [0, 1, T], [0, 0, 1]],  Gam = [T^2/2, T, 0].
 * L places the eigenvalues of (I - L C) Phi at exp(lambda_i T), lambda_i the roots
 * of s^3 + (a1/eps) s^2 + (a2/eps^2) s + a3/eps^3 (Ackermann on (Phi, C Phi),
 * closed form). L is recomputed whenever T changes.
 */
class Ehgo
{
public:
	/** @return false if the polynomial is not Hurwitz */
	bool configure(const Vec3 &a, double eps);
	void reset(const Vec3 &y, const Vec3 &ydot, const Vec3 &d) { _y = y; _ydot = ydot; _d = d; }
	void update(const Vec3 &y_meas, const Vec3 &w, double T);
	void setD(const Vec3 &d) { _d = d; }

	const Vec3 &y() const { return _y; }
	const Vec3 &ydot() const { return _ydot; }
	const Vec3 &d() const { return _d; }
	double L(int i) const { return _L[i]; }
	void gainFor(double T, double L[3]);

private:
	void computeGain(double T);

	// continuous error poles (in units of 1/eps): one real root r0 and either two real roots or a pair
	double _r0{0.0}, _r1{0.0}, _r2{0.0}, _re{0.0}, _im{0.0};
	bool _complex{false};
	double _eps{1.0};
	double _T{-1.0};
	double _L[3] {};
	Vec3 _y{}, _ydot{}, _d{};
};

/**
 * Theta_f'' = wf^2 (Theta_d - Theta_f) - 2 wf Theta_f' per axis, exact ZOH discretization.
 * With rate/acceleration limits (fastsim.py form, reduces to the linear filter when inactive):
 *   v_c = sat(wf/2 (Theta_d - Theta_f), vmax),  Theta_f'' = sat(2 wf (v_c - Theta_f'), amax),
 * integrated with 4 semi-implicit Euler sub-steps.
 */
class CommandFilter
{
public:
	void reset(const Vec3 &th) { _x = th; _dx.zero(); }
	void configure(const Vec3 &wf, double vmax, const Vec3 &amax) { _wf = wf; _vmax = vmax; _amax = amax; }
	Vec3 ddx(const Vec3 &u) const;
	void update(const Vec3 &u, double T);
	const Vec3 &x() const { return _x; }
	const Vec3 &dx() const { return _dx; }
	bool limited() const { return _vmax > 0.0 || _amax(0) > 0.0 || _amax(1) > 0.0 || _amax(2) > 0.0; }

private:
	double ddx1(int i, double u, double x, double dx) const;

	Vec3 _wf{60.0, 60.0, 60.0};
	double _vmax{0.0};
	Vec3 _amax{};
	Vec3 _x{}, _dx{};
};

struct Measurements {
	double t{0.0};              ///< time of this control sample [s]
	Vec3 Theta{};               ///< ZYX Euler angles (psi in (-pi, pi], unwrapped internally)
	bool new_position{false};   ///< a new position sample is available
	double t_position{0.0};     ///< its sample time [s]
	Vec3 p{};                   ///< latest position sample (NED) [m]
	// state feedback (Params::of = false) and logging
	Vec3 v{};                   ///< velocity [m/s]
	Vec3 Upsilon{};             ///< Euler-angle rates [rad/s]
	// thrust/torque actually applied over the previous control interval (after the allocator)
	bool applied_valid{false};
	double T_applied{0.0};      ///< [N]
	Vec3 tau_applied{};         ///< [N m]
	// sdsim-compatible ordering only (host validation): update the position EHGO at the end of this step
	bool legacy_position_update{false};
};

struct Reference {
	Vec3 p{}, v{}, a{};         ///< p_d, v_d, a_d (NED)
};

struct Output {
	double T{0.0};              ///< thrust command [N]
	Vec3 tau{};                 ///< torque command [N m] (body FRD)

	// signals of the laws
	Vec3 Theta{};               ///< measured Theta (psi unwrapped)
	Vec3 e_p{}, e_v_hat{}, alpha{}, alpha_dot{}, xi_hat{}, u{};
	Vec3 Theta_d{}, Theta_f{}, dTheta_f{}, ddTheta_f{};
	Vec3 eta{}, beta{}, beta_dot{}, e_U_hat{}, zeta_hat{}, Jinv_tau{};   ///< Jinv_tau = nu (desired Euler acceleration)

	// observers
	Vec3 p_hat{}, v_hat{}, Dv_hat{};           ///< position EHGO at its last update
	Vec3 v_used{};                             ///< velocity used by the law (prediction to t or measurement)
	Vec3 Theta_hat{}, Upsilon_hat{}, DU_hat{}; ///< attitude EHGO
	Vec3 Upsilon_used{};                       ///< Euler-angle rates used by the law
	double T_model{0.0};                       ///< thrust seen by the observers (motor model) [N]
	Vec3 tau_model{};                          ///< torque seen by the observers [N m]
	double T_pos_update{0.0};                  ///< T of the last position EHGO update [s] (0: no update this step)

	uint32_t sat_flags{0};
};

class Controller
{
public:
	/** @return false if a parameter is invalid (non-Hurwitz observer polynomial, bounds <= 0, ...) */
	bool setParams(const Params &p);
	const Params &params() const { return _p; }

	/**
	 * Reset at engagement.
	 * @param t time [s]
	 * @param p position (initial y_hat of the position EHGO)
	 * @param Theta attitude (initial y_hat of the attitude EHGO and of the command filter)
	 * @param T0 thrust currently applied (motor model state) [N]
	 */
	void reset(double t, const Vec3 &p, const Vec3 &Theta, double T0);

	/** reset the attitude EHGO output estimate (host validation of the sdsim initial conditions) */
	void resetAttitudeObserver(const Vec3 &y, const Vec3 &ydot, const Vec3 &d) { _att.reset(y, ydot, d); }

	/** reset the position EHGO (host simulation of the ideal model, observer started at the true velocity) */
	void resetPositionObserver(const Vec3 &y, const Vec3 &ydot, const Vec3 &d) { _pos.reset(y, ydot, d); }

	/** keep Dv_hat = DU_hat = 0 (vehicle on the ground: contact forces are not disturbances to learn) */
	void setHoldDisturbances(bool hold) { _hold_d = hold; }

	/** sdsim ordering (update after the law, measurement of the previous step): host validation only */
	void setLegacyOrdering(bool legacy, double Ts, double Tsp) { _legacy = legacy; _Ts = Ts; _Tsp = Tsp; }

	Output step(const Measurements &meas, const Reference &ref);

	bool engaged() const { return _engaged; }
	void disengage() { _engaged = false; }

	/** command filter state Theta_f (after the update of the last step) */
	Vec3 filterState() const { return _filt.x(); }

private:
	struct WSeg {
		double t0;
		Vec3 w;
	};

	void pushW(double t0, const Vec3 &w);
	Vec3 integrateW(double ta, double tb) const;
	void control(const Vec3 &p_meas, const Vec3 &Th, const Vec3 &v_used, const Vec3 &U_used, const Reference &ref,
		     Output &o);

	Params _p{};
	Ehgo _pos{};
	Ehgo _att{};
	CommandFilter _filt{};

	bool _engaged{false};
	bool _hold_d{false};
	bool _legacy{false};
	double _Ts{0.001}, _Tsp{0.01};

	double _t_prev{0.0};
	double _psi_prev{0.0};
	double _psi_alloc{0.0};            ///< heading used by tilt_meas_yaw (low-passed measurement)
	Vec3 _Th_prev{};

	// motor model (applied inputs seen by the observers)
	double _T_m{0.0};
	Vec3 _tau_m{};
	double _T_cmd{0.0};
	Vec3 _tau_cmd{};

	// position EHGO input history: w_v on [t0_j, t0_{j+1}), last segment until _t_now
	static constexpr int kWBuf = 256;
	WSeg _wbuf[kWBuf] {};
	int _w_head{0};   ///< index of the newest segment
	int _w_count{0};
	double _t_now{0.0};
	double _t_pos{0.0}; ///< time of the last position EHGO update

	// legacy (sdsim) accumulator
	Vec3 _wacc{};
	double _tsince{0.0};
	Vec3 _p_held{};

	// position prediction between samples (Params::p_pred)
	Vec3 _p_pred{};
	Vec3 _v_pred_prev{};
	double _t_pred{0.0};
};

} // namespace blf
