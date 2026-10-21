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
 * @file blf_params.c
 *
 * Parameters of blf_control (BLF + EHGO output-feedback multirotor controller).
 * Defaults: gains = seed gains of the spec (Python sampled-data model, paper
 * vehicle), bounds = paper, saturations = paper Sec. IV-D, spec-exact command
 * filter and observers; vehicle constants = Gazebo x500 (scripts/normalization.py).
 * The x500 airframe (4060_gz_x500_blf) sets the retuned values.
 */

/* ------------------------------------------------------------------ position gains */

/**
 * Position gain k (x)
 * @min 0.0
 * @decimal 3
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_K_X, 540.0f);

/**
 * Position gain k (y)
 * @min 0.0
 * @decimal 3
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_K_Y, 1.3f);

/**
 * Position gain k (z)
 * @min 0.0
 * @decimal 3
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_K_Z, 1.05f);

/**
 * Velocity gain sigma (x)
 * @min 0.0
 * @decimal 3
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_SIG_X, 2.7f);

/**
 * Velocity gain sigma (y)
 * @min 0.0
 * @decimal 3
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_SIG_Y, 12.0f);

/**
 * Velocity gain sigma (z)
 * @min 0.0
 * @decimal 3
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_SIG_Z, 7.7f);

/* ------------------------------------------------------------------ attitude gains */

/**
 * Attitude gain kappa (roll)
 * @min 0.0
 * @decimal 3
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_KAP_R, 0.9f);

/**
 * Attitude gain kappa (pitch)
 * @min 0.0
 * @decimal 3
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_KAP_P, 45.0f);

/**
 * Attitude gain kappa (yaw)
 * @min 0.0
 * @decimal 3
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_KAP_Y, 1.1f);

/**
 * Attitude-rate gain mu (roll)
 * @min 0.0
 * @decimal 3
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_MU_R, 14.5f);

/**
 * Attitude-rate gain mu (pitch)
 * @min 0.0
 * @decimal 3
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_MU_P, 7.8f);

/**
 * Attitude-rate gain mu (yaw)
 * @min 0.0
 * @decimal 3
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_MU_Y, 6.4f);

/* ------------------------------------------------------------------ bounds (paper) */

/**
 * Position error bound l_p (x)
 * @unit m
 * @min 0.001
 * @decimal 3
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_LP_X, 0.097f);

/**
 * Position error bound l_p (y)
 * @unit m
 * @min 0.001
 * @decimal 3
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_LP_Y, 1.746f);

/**
 * Position error bound l_p (z)
 * @unit m
 * @min 0.001
 * @decimal 3
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_LP_Z, 1.746f);

/**
 * Velocity error bound m_v (x)
 * @unit m/s
 * @min 0.001
 * @decimal 3
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_MV_X, 0.485f);

/**
 * Velocity error bound m_v (y)
 * @unit m/s
 * @min 0.001
 * @decimal 3
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_MV_Y, 1.455f);

/**
 * Velocity error bound m_v (z)
 * @unit m/s
 * @min 0.001
 * @decimal 3
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_MV_Z, 1.164f);

/**
 * Attitude error bound l_Theta (roll)
 * @unit rad
 * @min 0.001
 * @decimal 3
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_LT_R, 1.4f);

/**
 * Attitude error bound l_Theta (pitch)
 * @unit rad
 * @min 0.001
 * @decimal 3
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_LT_P, 1.4f);

/**
 * Attitude error bound l_Theta (yaw)
 * @unit rad
 * @min 0.001
 * @decimal 3
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_LT_Y, 2.1f);

/* ------------------------------------------------------------------ command filter */

/**
 * Command filter natural frequency (roll, pitch)
 *
 * Theta_f'' = wf^2 (Theta_d - Theta_f) - 2 wf Theta_f'
 *
 * @unit rad/s
 * @min 0.1
 * @decimal 2
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_WF, 60.0f);

/**
 * Command filter natural frequency (yaw)
 *
 * 0: same as BLF_WF (spec).
 *
 * @unit rad/s
 * @min 0.0
 * @decimal 2
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_WF_YAW, 0.0f);

/**
 * Command filter rate limit
 *
 * v_c = sat(wf/2 (Theta_d - Theta_f), BLF_FLT_VMAX) (fastsim.py form). 0: off (linear filter).
 *
 * @unit rad/s
 * @min 0.0
 * @decimal 2
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_FLT_VMAX, 0.0f);

/**
 * Command filter angular-acceleration limit (roll, pitch)
 *
 * Theta_f'' = sat(2 wf (v_c - Theta_f'), amax). 0: off.
 *
 * @unit rad/s^2
 * @min 0.0
 * @decimal 1
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_FLT_AMAX_RP, 0.0f);

/**
 * Command filter angular-acceleration limit (yaw)
 *
 * 0: off.
 *
 * @unit rad/s^2
 * @min 0.0
 * @decimal 2
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_FLT_AMAX_Y, 0.0f);

/* ------------------------------------------------------------------ observers */

/**
 * Position EHGO time scale eps_a
 * @unit s
 * @min 0.0005
 * @decimal 4
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_EPS_A, 0.03f);

/**
 * Attitude EHGO time scale eps_b
 * @unit s
 * @min 0.0005
 * @decimal 4
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_EPS_B, 0.008f);

/**
 * Position EHGO polynomial a1 (s^3 + a1/eps s^2 + a2/eps^2 s + a3/eps^3)
 * @min 0.0
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_A1, 21.0f);

/**
 * Position EHGO polynomial a2
 * @min 0.0
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_A2, 146.0f);

/**
 * Position EHGO polynomial a3
 * @min 0.0
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_A3, 336.0f);

/**
 * Attitude EHGO polynomial b1
 * @min 0.0
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_B1, 12.0f);

/**
 * Attitude EHGO polynomial b2
 * @min 0.0
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_B2, 47.0f);

/**
 * Attitude EHGO polynomial b3
 * @min 0.0
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_B3, 60.0f);

/**
 * Motor time constant of the applied-input model seen by the observers
 *
 * First-order lag of the applied thrust and torque. 0: paper exact (no lag).
 *
 * @unit s
 * @min 0.0
 * @max 0.2
 * @decimal 4
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_TAU_MOT, 0.025f);

/**
 * Yaw-torque time constant of the applied-input model
 *
 * -1: BLF_TAU_MOT. (In Gazebo the yaw torque responds with ~3.5 ms, roll/pitch/thrust ~20 ms.)
 *
 * @unit s
 * @min -1.0
 * @max 0.2
 * @decimal 4
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_TAU_MOT_Y, -1.0f);

/**
 * Observer input: allocated thrust and torque
 *
 * 1: both EHGOs use the thrust and torque actually allocated to the rotors, i.e. the latest
 * output of the control allocator after its desaturation and clipping (actuator_motors times
 * the rotor effectiveness of CA_ROTORi), passed through the motor model (BLF_TAU_MOT,
 * BLF_TAU_MOT_Y); when no new allocator output arrived, the last one (still applied by the
 * motors) is kept. Allocator saturation is then not learned as a disturbance.
 * 0: the commanded thrust and torque of the law (spec).
 *
 * @boolean
 * @group BLF Control
 */
PARAM_DEFINE_INT32(BLF_OBS_ALLOC, 1);

/**
 * Exact torque map
 *
 * 1: the attitude law gives the desired Euler-angle acceleration nu (= J^-1 tau of the paper) and the torque is
 * tau = J (W(Theta) nu + dW/dt Upsilon) + omega x J omega, omega = W(Theta) Upsilon; the attitude EHGO uses the
 * same model, so DU_hat estimates only the external disturbance. 0: tau = J nu, observer with f(Upsilon) (paper).
 *
 * @boolean
 * @group BLF Control
 */
PARAM_DEFINE_INT32(BLF_EXACT_MAP, 1);

/**
 * Keep f(Upsilon) in the attitude law with the exact torque map (legacy)
 *
 * With BLF_EXACT_MAP = 1 the map already cancels the gyroscopic terms, so the desired Euler-angle
 * acceleration nu does not contain -f(Upsilon) (0). 1: nu keeps -f(Upsilon_hat) as in the campaign of
 * airframe 4061 (uncancelled term).
 *
 * @boolean
 * @group BLF Control
 */
PARAM_DEFINE_INT32(BLF_EXMAP_F, 0);

/**
 * Roll/pitch setpoints at the measured heading
 *
 * The desired roll and pitch are computed from the thrust direction Rd3 = -u/|u| at the measured
 * heading psi and the yaw loop tracks psi_d separately, so that a heading error does not rotate the
 * horizontal thrust. 1: construction of the supplementary material (Sec. II) with the heading vector
 * x_c = (cos psi, sin psi, 0) (equal to the paper's allocation when psi = psi_d); 2: exact ZYX inversion
 * R(phi_d, theta_d, psi) e3 = Rd3 with yaw setpoint psi_d. 0: construction with x_d = (cos psi_d,
 * sin psi_d, 0) (paper).
 *
 * @value 0 paper (x_d)
 * @value 1 measured heading, construction of the paper
 * @value 2 measured heading, exact ZYX inversion
 * @group BLF Control
 */
PARAM_DEFINE_INT32(BLF_TILT_MEASYAW, 1);

/**
 * Heading filter of the roll/pitch setpoints
 *
 * With BLF_TILT_MEASYAW = 1: time constant of the first-order low-pass of the measured heading used to
 * compute the roll/pitch setpoints (0: raw heading).
 *
 * @unit s
 * @min 0.0
 * @max 2.0
 * @decimal 3
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_TILT_YAW_TC, 0.0f);

/**
 * Safe extension of the position law outside the constraint set
 *
 * 1: the errors are not clamped; beyond BLF_SAFE_RHO of the bounds lp, mv the barrier terms
 * eps/(lp^2 - eps^2) and e_v/(mv^2 - e_v^2) are replaced by their C1 linear continuation (tangent at
 * BLF_SAFE_RHO of the bound), so that the restoring and damping actions keep growing outside the set;
 * the virtual control alpha = -k (lp^2 - eps^2) eps is continued C1 linearly beyond
 * min(BLF_SAFE_RHO, 1/sqrt(3)) lp (at lp/sqrt(3) its slope is zero: alpha is held at its extremum and
 * alpha_dot = 0), with alpha_dot = (d alpha/d e_p) e_v consistent with the continuation, so that alpha_dot
 * never feeds the velocity back positively. Identical to the paper law while |e_p| <= min(BLF_SAFE_RHO,
 * 1/sqrt(3)) lp and |e_v| <= BLF_SAFE_RHO mv (the barrier terms: while |e_p| <= BLF_SAFE_RHO lp).
 * 0: paper law, errors clamped to 0.995 of the bounds in the barrier terms.
 *
 * @boolean
 * @group BLF Control
 */
PARAM_DEFINE_INT32(BLF_SAFE_EXT, 1);

/**
 * Threshold of the safe extension
 *
 * Fraction of the bounds lp, mv beyond which the barrier terms are continued linearly (BLF_SAFE_EXT).
 *
 * @min 0.5
 * @max 0.99
 * @decimal 3
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_SAFE_RHO, 0.9f);

/**
 * Position law with the barrier on xi
 *
 * 1: barrier Lyapunov function on xi = e_v - alpha with bound BLF_B_* instead of the velocity barrier:
 * u = -Dv_hat - g e_z + dv_d/dt + alpha_dot - xi rho - gamma (b^2 - xi^2) eps / (lp^2 - eps^2),
 * rho = sigma + sigma^b xi^2 / (b^2 - xi^2), which gives dV/dt = -sum gamma k eps^2 - sum rho xi^2 / (b^2 - xi^2)
 * and |e_v| < b + 2 k lp^3 / (3 sqrt(3)) (gamma: BLF_GAM_*, sigma^b: BLF_SIGB_*).
 * With BLF_SAFE_EXT the damping term is continued beyond BLF_SAFE_RHO b by its tangent and the factor
 * b^2 - xi^2 by a positive C1 decay.
 * 0: law of the CDC paper (velocity barrier on BLF_MV_*, + alpha/2).
 *
 * @boolean
 * @group BLF Control
 */
PARAM_DEFINE_INT32(BLF_XI_BARRIER, 0);

/**
 * Bound b of xi, x axis (BLF_XI_BARRIER)
 *
 * @unit m/s
 * @min 0.01
 * @max 20.0
 * @decimal 3
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_B_X, 1.0f);

/**
 * Bound b of xi, y axis (BLF_XI_BARRIER)
 *
 * @unit m/s
 * @min 0.01
 * @max 20.0
 * @decimal 3
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_B_Y, 1.0f);

/**
 * Bound b of xi, z axis (BLF_XI_BARRIER)
 *
 * @unit m/s
 * @min 0.01
 * @max 20.0
 * @decimal 3
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_B_Z, 1.0f);

/**
 * Weight gamma of the position term, x axis (BLF_XI_BARRIER)
 *
 * Position term - gamma (b^2 - xi^2) eps / (lp^2 - eps^2) of the xi-barrier law; linearized stiffness
 * sigma k lp^2 + gamma b^2 / lp^2.
 *
 * @min 0.001
 * @max 100.0
 * @decimal 3
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_GAM_X, 1.0f);

/**
 * Weight gamma of the position term, y axis (BLF_XI_BARRIER)
 *
 * Position term - gamma (b^2 - xi^2) eps / (lp^2 - eps^2) of the xi-barrier law; linearized stiffness
 * sigma k lp^2 + gamma b^2 / lp^2.
 *
 * @min 0.001
 * @max 100.0
 * @decimal 3
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_GAM_Y, 1.0f);

/**
 * Weight gamma of the position term, z axis (BLF_XI_BARRIER)
 *
 * Position term - gamma (b^2 - xi^2) eps / (lp^2 - eps^2) of the xi-barrier law; linearized stiffness
 * sigma k lp^2 + gamma b^2 / lp^2.
 *
 * @min 0.001
 * @max 100.0
 * @decimal 3
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_GAM_Z, 1.0f);

/**
 * Barrier damping sigma^b, x axis (BLF_XI_BARRIER)
 *
 * Damping - xi (sigma + sigma^b xi^2 / (b^2 - xi^2)) of the xi-barrier law (0: linear - sigma xi;
 * sigma^b = sigma: - sigma b^2 xi / (b^2 - xi^2)).
 *
 * @min 0.0
 * @max 100.0
 * @decimal 3
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_SIGB_X, 0.0f);

/**
 * Barrier damping sigma^b, y axis (BLF_XI_BARRIER)
 *
 * Damping - xi (sigma + sigma^b xi^2 / (b^2 - xi^2)) of the xi-barrier law (0: linear - sigma xi;
 * sigma^b = sigma: - sigma b^2 xi / (b^2 - xi^2)).
 *
 * @min 0.0
 * @max 100.0
 * @decimal 3
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_SIGB_Y, 0.0f);

/**
 * Barrier damping sigma^b, z axis (BLF_XI_BARRIER)
 *
 * Damping - xi (sigma + sigma^b xi^2 / (b^2 - xi^2)) of the xi-barrier law (0: linear - sigma xi;
 * sigma^b = sigma: - sigma b^2 xi / (b^2 - xi^2)).
 *
 * @min 0.0
 * @max 100.0
 * @decimal 3
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_SIGB_Z, 0.0f);

/**
 * Disturbance compensation
 *
 * 0: Dv_hat = DU_hat = 0 in the control laws (observers keep running).
 *
 * @boolean
 * @group BLF Control
 */
PARAM_DEFINE_INT32(BLF_COMP, 1);

/**
 * Compensation channels (diagnostics)
 *
 * With BLF_COMP = 1: bit 0 uses Dv_hat in the position law, bits 1, 2, 3 use DU_hat in the roll,
 * pitch and yaw laws. 15 (all) is the paper/spec.
 *
 * @min 0
 * @max 15
 * @bit 0 position (Dv_hat)
 * @bit 1 roll (DU_hat)
 * @bit 2 pitch (DU_hat)
 * @bit 3 yaw (DU_hat)
 * @group BLF Control
 */
PARAM_DEFINE_INT32(BLF_COMP_MASK, 15);

/**
 * Output feedback
 *
 * 1: only position and attitude are measured (paper). 0: state feedback with the
 * EKF velocity and the Euler-angle rates computed from the gyro.
 *
 * @boolean
 * @group BLF Control
 */
PARAM_DEFINE_INT32(BLF_OF, 1);

/* ------------------------------------------------------------------ saturations */

/**
 * Clip of Dv_hat and DU_hat in the laws
 * @min 0.0
 * @decimal 1
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_DSAT, 60.0f);

/**
 * Maximum tilt of u
 * @unit deg
 * @min 1.0
 * @max 89.0
 * @decimal 1
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_TILT_MAX, 70.0f);

/**
 * Minimum upward acceleration command (u_3 <= -BLF_U3_MIN)
 * @unit m/s^2
 * @min 0.0
 * @decimal 2
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_U3_MIN, 1.0f);

/**
 * Maximum thrust T_max
 *
 * 0: BLF_FMAX (thrust at normalized thrust 1).
 *
 * @unit N
 * @min 0.0
 * @decimal 2
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_T_MAX, 0.0f);

/**
 * Vertical priority in the thrust saturation
 *
 * 1: T <= T_max is enforced by reducing the horizontal part of u first.
 * 0: the whole u is scaled (sdsim.py).
 *
 * @boolean
 * @group BLF Control
 */
PARAM_DEFINE_INT32(BLF_SAT_VPRIO, 0);

/**
 * Position prediction between samples
 *
 * 1: between position samples the law uses the last sample propagated with the
 * predicted velocity. 0: the held sample (sdsim.py).
 *
 * @boolean
 * @group BLF Control
 */
PARAM_DEFINE_INT32(BLF_PPRED, 0);

/* ------------------------------------------------------------------ vehicle model */

/**
 * Mass
 * @unit kg
 * @min 0.01
 * @decimal 4
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_MASS, 2.0643f);

/**
 * Inertia J_xx
 * @unit kg m^2
 * @min 0.0001
 * @decimal 5
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_JXX, 0.02384f);

/**
 * Inertia J_yy
 * @unit kg m^2
 * @min 0.0001
 * @decimal 5
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_JYY, 0.02394f);

/**
 * Inertia J_zz
 * @unit kg m^2
 * @min 0.0001
 * @decimal 5
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_JZZ, 0.04400f);

/**
 * Thrust at normalized thrust 1
 * @unit N
 * @min 0.1
 * @decimal 3
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_FMAX, 34.194f);

/**
 * Roll torque at normalized torque 1
 * @unit Nm
 * @min 0.001
 * @decimal 4
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_TQMAX_X, 4.2072f);

/**
 * Pitch torque at normalized torque 1
 * @unit Nm
 * @min 0.001
 * @decimal 4
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_TQMAX_Y, 4.2072f);

/**
 * Yaw torque at normalized torque 1
 * @unit Nm
 * @min 0.001
 * @decimal 4
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_TQMAX_Z, 0.5471f);

/**
 * Heading of x_d in the allocation
 *
 * x_d = (cos psi_d, sin psi_d, 0); spec: 0.
 *
 * @unit deg
 * @min -180.0
 * @max 180.0
 * @decimal 1
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_PSI_D, 0.0f);

/* ------------------------------------------------------------------ flight management and scenarios */

/**
 * Flight command
 *
 * Set by the flight scripts, reset by the module when executed.
 *
 * @value 0 Hover
 * @value 1 Start scenario (t = 0)
 * @value 2 Land
 * @value 3 Step test (BLF_STEP_*)
 * @group BLF Control
 */
PARAM_DEFINE_INT32(BLF_CMD, 0);

/**
 * Flying controller
 *
 * 0: blf_control (offboard thrust and torque). 1: the standard PX4 multicopter cascade
 * (mc_pos_control, mc_att_control, mc_rate_control; scenario S2): blf_control only publishes the
 * reference of every flight phase as an offboard position setpoint with velocity and acceleration
 * feed-forward, the disturbance wrench and blf_debug (errors with respect to the reference and to the
 * PX4 attitude setpoint). The PX4 controllers must be running (airframe 4062).
 *
 * @value 0 blf_control
 * @value 1 PX4 cascade (S2)
 * @reboot_required true
 * @group BLF Control
 */
PARAM_DEFINE_INT32(BLF_PX4, 0);

/**
 * Scenario
 *
 * @value 0 Hover (no reference change, no disturbance)
 * @value 1 S1: elliptical helix with the paper disturbances
 * @value 2 Hover with the paper disturbances
 * @group BLF Control
 */
PARAM_DEFINE_INT32(BLF_SCEN, 1);

/**
 * Disturbance scale
 *
 * Multiplies the injected force and torque (F_ext = m Dv_paper / 4.34, tau_ext = J DU).
 *
 * @min 0.0
 * @max 2.0
 * @decimal 2
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_DIST_SCALE, 1.0f);

/**
 * S1 duration
 * @unit s
 * @min 0.5
 * @decimal 2
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_S1_T, 6.0f);

/**
 * S1 braking time after the helix (quintic to rest)
 * @unit s
 * @min 0.2
 * @decimal 2
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_S1_BRK, 2.0f);

/**
 * S1 vertical offset of the helix
 *
 * p_d = H + (0.4 t, 0.4 sin(pi t), -0.6 cos(pi t) + BLF_S1_ZOFF): 0 gives
 * e_p(0) = (0, 0, 0.6) as in the paper.
 *
 * @unit m
 * @decimal 2
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_S1_ZOFF, 0.0f);

/**
 * Takeoff altitude above the arming point (hover point H)
 * @unit m
 * @min 0.5
 * @decimal 2
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_TKO_ALT, 2.5f);

/**
 * Takeoff duration (quintic reference)
 * @unit s
 * @min 1.0
 * @decimal 2
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_TKO_T, 5.0f);

/**
 * Landing speed
 * @unit m/s
 * @min 0.1
 * @decimal 2
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_LND_VEL, 0.5f);

/**
 * Step test: axis
 *
 * @value 0 Roll torque
 * @value 1 Pitch torque
 * @value 2 Yaw torque
 * @value 3 Thrust
 * @value 4 Hover point x
 * @value 5 Hover point y
 * @value 6 Hover point z
 * @group BLF Control
 */
PARAM_DEFINE_INT32(BLF_STEP_AX, 0);

/**
 * Step test: amplitude
 *
 * Torque [N m] or thrust [N] added to the command (doublet +A, -A), or hover point offset [m].
 *
 * @decimal 3
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_STEP_AMP, 0.2f);

/**
 * Step test: duration of each half of the doublet
 * @unit s
 * @min 0.005
 * @decimal 3
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_STEP_T, 0.1f);

/**
 * Wind model of the simulation (scenario S3)
 *
 * 1: the BlfWrenchSystem Gazebo plugin runs the wind model with the wind of BLF_WIND_SPD/DIR/GUST: gz wind entity
 * (rotor drag of the MulticopterMotorModel with the velocity relative to the air) and quadratic body drag.
 * The controller does not use it. 0: no wind, no body drag (S1/S2).
 *
 * @boolean
 * @group BLF Control
 */
PARAM_DEFINE_INT32(BLF_WIND_EN, 0);

/**
 * Mean wind speed (scenario S3)
 *
 * The mean wind follows changes of this parameter with the first-order time constant BLF_WIND_TC.
 *
 * @unit m/s
 * @min 0.0
 * @max 20.0
 * @decimal 2
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_WIND_SPD, 0.0f);

/**
 * Wind direction (scenario S3)
 *
 * Direction toward which the wind blows, NED heading (90: toward +y, east, lateral to the S1 helix that
 * advances along x).
 *
 * @unit deg
 * @min -180.0
 * @max 360.0
 * @decimal 1
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_WIND_DIR, 90.0f);

/**
 * Gusts (scenario S3)
 *
 * Added to the mean wind along its direction while a scenario runs (scenario clock t). 1: three discrete
 * 1-cosine gusts (MIL-F-8785C shape, A/2 (1 - cos(2 pi (t - t0)/d))) of amplitude A = BLF_WIND_GAMP (default 3 m/s):
 * +A, d = 1.0 s at t0 = 1.0 s; -A, d = 1.0 s at t0 = 2.5 s; +A, d = 0.5 s at t0 = 4.0 s.
 *
 * @value 0 None
 * @value 1 1-cosine gust sequence
 * @group BLF Control
 */
PARAM_DEFINE_INT32(BLF_WIND_GUST, 0);

/**
 * Gust amplitude (scenario S3)
 *
 * Amplitude A of the 1-cosine gusts of BLF_WIND_GUST 1 (gusts +A, -A, +A added to the mean wind).
 *
 * @unit m/s
 * @min 0.0
 * @max 15.0
 * @decimal 2
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_WIND_GAMP, 3.0f);

/**
 * Wind ramp time constant (scenario S3)
 *
 * First-order time constant of the mean wind after a change of BLF_WIND_SPD.
 *
 * @unit s
 * @min 0.05
 * @max 10.0
 * @decimal 2
 * @group BLF Control
 */
PARAM_DEFINE_FLOAT(BLF_WIND_TC, 1.0f);
