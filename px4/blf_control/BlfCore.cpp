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

#include "BlfCore.hpp"

namespace blf
{

static constexpr double kPi = 3.14159265358979323846;

Dcm rotZYX(const Vec3 &th)
{
	const double c1 = cos(th(0)), s1 = sin(th(0));
	const double c2 = cos(th(1)), s2 = sin(th(1));
	const double c3 = cos(th(2)), s3 = sin(th(2));
	Dcm R;
	R(0, 0) = c2 * c3; R(0, 1) = s1 * s2 * c3 - c1 * s3; R(0, 2) = c1 * s2 * c3 + s1 * s3;
	R(1, 0) = c2 * s3; R(1, 1) = s1 * s2 * s3 + c1 * c3; R(1, 2) = c1 * s2 * s3 - s1 * c3;
	R(2, 0) = -s2;     R(2, 1) = s1 * c2;                R(2, 2) = c1 * c2;
	return R;
}

Vec3 eulerRates(const Vec3 &th, const Vec3 &omega)
{
	const double c1 = cos(th(0)), s1 = sin(th(0));
	const double c2 = cos(th(1)), t2 = tan(th(1));
	const double qr = omega(1) * s1 + omega(2) * c1;
	return Vec3(omega(0) + qr * t2, omega(1) * c1 - omega(2) * s1, qr / c2);
}

Vec3 bodyRates(const Vec3 &th, const Vec3 &U)
{
	const double c1 = cos(th(0)), s1 = sin(th(0));
	const double c2 = cos(th(1)), s2 = sin(th(1));
	return Vec3(U(0) - s2 * U(2), c1 * U(1) + s1 * c2 * U(2), -s1 * U(1) + c1 * c2 * U(2));
}

Vec3 wdotTimesU(const Vec3 &th, const Vec3 &U)
{
	// W = [[1, 0, -s2], [0, c1, s1 c2], [0, -s1, c1 c2]]; dW/dt from dphi = U(0), dtheta = U(1)
	const double c1 = cos(th(0)), s1 = sin(th(0));
	const double c2 = cos(th(1)), s2 = sin(th(1));
	const double dph = U(0), dth = U(1), dps = U(2);
	return Vec3(-c2 * dth * dps,
		    -s1 * dph * dth + (c1 * c2 * dph - s1 * s2 * dth) * dps,
		    -c1 * dph * dth + (-s1 * c2 * dph - c1 * s2 * dth) * dps);
}

Vec3 torqueFromEulerAccel(const Vec3 &nu, const Vec3 &th, const Vec3 &U, const Vec3 &J)
{
	const Vec3 om = bodyRates(th, U);
	const Vec3 omdot = bodyRates(th, nu) + wdotTimesU(th, U);
	return J.emult(omdot) + om.cross(J.emult(om));
}

Vec3 eulerAccelFromTorque(const Vec3 &tau, const Vec3 &th, const Vec3 &U, const Vec3 &J)
{
	const Vec3 om = bodyRates(th, U);
	const Vec3 omdot = (tau - om.cross(J.emult(om))).edivide(J);
	return eulerRates(th, omdot - wdotTimesU(th, U));
}

double wrapPi(double a)
{
	a = fmod(a + kPi, 2.0 * kPi);

	if (a <= 0.0) {
		a += 2.0 * kPi;
	}

	return a - kPi;
}

// ------------------------------------------------------------------------------------------------- Ehgo

bool Ehgo::configure(const Vec3 &a, double eps)
{
	// roots of s^3 + a1 s^2 + a2 s + a3 (the error poles are these divided by eps)
	const double a1 = a(0), a2 = a(1), a3 = a(2);

	if (!(a1 > 0.0 && a2 > 0.0 && a3 > 0.0 && a1 * a2 > a3 && eps > 0.0)) {
		return false;
	}

	// real root in (-M, 0): p(0) = a3 > 0, p(-M) < 0
	auto p = [&](double s) { return ((s + a1) * s + a2) * s + a3; };
	double lo = -(1.0 + fmax(a1, fmax(a2, a3)));
	double hi = 0.0;

	for (int i = 0; i < 200; i++) {
		const double mid = 0.5 * (lo + hi);

		if (p(mid) > 0.0) {
			hi = mid;

		} else {
			lo = mid;
		}
	}

	_r0 = 0.5 * (lo + hi);

	// deflate: s^2 + b s + c
	const double b = a1 + _r0;
	const double c = a2 + _r0 * b;
	const double disc = b * b - 4.0 * c;

	if (disc >= 0.0) {
		_complex = false;
		_r1 = 0.5 * (-b + sqrt(disc));
		_r2 = 0.5 * (-b - sqrt(disc));

	} else {
		_complex = true;
		_re = -0.5 * b;
		_im = 0.5 * sqrt(-disc);
	}

	_eps = eps;
	_T = -1.0;
	return true;
}

void Ehgo::gainFor(double T, double L[3])
{
	// desired characteristic polynomial z^3 + c2 z^2 + c1 z + c0 with z_i = exp(lambda_i T)
	const double z0 = exp(_r0 * T / _eps);
	double c2, c1, c0;

	if (_complex) {
		const double q1 = -2.0 * exp(_re * T / _eps) * cos(_im * T / _eps);
		const double q0 = exp(2.0 * _re * T / _eps);
		c2 = q1 - z0;
		c1 = q0 - z0 * q1;
		c0 = -z0 * q0;

	} else {
		const double z1 = exp(_r1 * T / _eps);
		const double z2 = exp(_r2 * T / _eps);
		c2 = -(z0 + z1 + z2);
		c1 = z0 * z1 + z0 * z2 + z1 * z2;
		c0 = -z0 * z1 * z2;
	}

	// Ackermann for the pair (Phi, C Phi): L = p(Phi) O^-1 e3, O = [C Phi; C Phi^2; C Phi^3],
	// O^-1 e3 = (1, -3/(2T), 1/T^2), p(Phi) = [[s0, s1 T, s2 T^2/2], [0, s0, s1 T], [0, 0, s0]]
	const double s0 = 1.0 + c2 + c1 + c0;
	const double s1 = 3.0 + 2.0 * c2 + c1;
	const double s2 = 9.0 + 4.0 * c2 + c1;
	L[0] = s0 - 1.5 * s1 + 0.5 * s2;
	L[1] = (s1 - 1.5 * s0) / T;
	L[2] = s0 / (T * T);
}

void Ehgo::computeGain(double T)
{
	gainFor(T, _L);
	_T = T;
}

void Ehgo::update(const Vec3 &y_meas, const Vec3 &w, double T)
{
	if (!(T > 0.0)) {
		return;
	}

	if (fabs(T - _T) > 1e-9) {
		computeGain(T);
	}

	for (int i = 0; i < 3; i++) {
		const double acc = _d(i) + w(i);
		const double y_m = _y(i) + T * _ydot(i) + 0.5 * T * T * acc;
		const double ydot_m = _ydot(i) + T * acc;
		const double e = y_meas(i) - y_m;
		_y(i) = y_m + _L[0] * e;
		_ydot(i) = ydot_m + _L[1] * e;
		_d(i) = _d(i) + _L[2] * e;
	}
}

// ------------------------------------------------------------------------------------------------- CommandFilter

double CommandFilter::ddx1(int i, double u, double x, double dx) const
{
	const double wf = _wf(i);

	if (!limited()) {
		return wf * wf * (u - x) - 2.0 * wf * dx;
	}

	double vc = 0.5 * wf * (u - x);

	if (_vmax > 0.0) {
		vc = fmax(-_vmax, fmin(_vmax, vc));
	}

	double a = 2.0 * wf * (vc - dx);

	if (_amax(i) > 0.0) {
		a = fmax(-_amax(i), fmin(_amax(i), a));
	}

	return a;
}

Vec3 CommandFilter::ddx(const Vec3 &u) const
{
	return Vec3(ddx1(0, u(0), _x(0), _dx(0)), ddx1(1, u(1), _x(1), _dx(1)), ddx1(2, u(2), _x(2), _dx(2)));
}

void CommandFilter::update(const Vec3 &u, double T)
{
	for (int i = 0; i < 3; i++) {
		const double wf = _wf(i);

		if (!limited()) {
			// x'' = wf^2 (u - x) - 2 wf x': e^{AT} = e^{-wT} [[1 + wT, T], [-w^2 T, 1 - wT]],
			// B_d = [1 - e^{-wT}(1 + wT), w^2 T e^{-wT}]
			const double e = exp(-wf * T);
			const double a11 = e * (1.0 + wf * T), a12 = e * T;
			const double a21 = -e * wf * wf * T, a22 = e * (1.0 - wf * T);
			const double b1 = 1.0 - e * (1.0 + wf * T), b2 = wf * wf * T * e;
			const double x = _x(i), dx = _dx(i);
			_x(i) = a11 * x + a12 * dx + b1 * u(i);
			_dx(i) = a21 * x + a22 * dx + b2 * u(i);

		} else {
			static constexpr int kSub = 4;
			const double h = T / kSub;

			for (int k = 0; k < kSub; k++) {
				_dx(i) += h * ddx1(i, u(i), _x(i), _dx(i));
				_x(i) += h * _dx(i);
			}
		}
	}
}

// ------------------------------------------------------------------------------------------------- Controller

bool Controller::setParams(const Params &p)
{
	for (int i = 0; i < 3; i++) {
		if (!(p.lp(i) > 0.0 && p.mv(i) > 0.0 && p.lT(i) > 0.0 && p.J(i) > 0.0)) {
			return false;
		}
	}

	if (!(p.m > 0.0 && p.wf > 0.0 && p.T_max > 0.0 && p.tau_mot >= 0.0)) {
		return false;
	}

	Ehgo pos = _pos, att = _att;

	if (!pos.configure(p.abar, p.eps_a) || !att.configure(p.bbar, p.eps_b)) {
		return false;
	}

	if (!(p.wf_yaw > 0.0 && p.flt_vmax >= 0.0)) {
		return false;
	}

	if (!(p.safe_rho > 0.0 && p.safe_rho < 1.0)) {
		return false;
	}

	if (p.xi_barrier && !(p.b(0) > 0.0 && p.b(1) > 0.0 && p.b(2) > 0.0 && p.gam(0) > 0.0 && p.gam(1) > 0.0 && p.gam(2) > 0.0
			       && p.sigb(0) >= 0.0 && p.sigb(1) >= 0.0 && p.sigb(2) >= 0.0)) {
		return false;
	}

	// keep the observer and filter states, change only the gains
	_pos.configure(p.abar, p.eps_a);
	_att.configure(p.bbar, p.eps_b);
	_filt.configure(Vec3(p.wf, p.wf, p.wf_yaw), p.flt_vmax, p.flt_amax);
	_p = p;
	return true;
}

void Controller::reset(double t, const Vec3 &p, const Vec3 &Theta, double T0)
{
	_pos.reset(p, Vec3{}, Vec3{});
	_att.reset(Theta, Vec3{}, Vec3{});
	_filt.reset(Theta);
	_T_m = T0;
	_tau_m.zero();
	_T_cmd = T0;
	_tau_cmd.zero();
	_w_head = 0;
	_w_count = 0;
	_t_now = t;
	_t_pos = t;
	_t_prev = t;
	_psi_prev = Theta(2);
	_psi_alloc = Theta(2);
	_Th_prev = Theta;
	_p_held = p;
	_wacc.zero();
	_tsince = 0.0;
	_p_pred = p;
	_v_pred_prev.zero();
	_t_pred = t;
	_engaged = true;
}

void Controller::pushW(double t0, const Vec3 &w)
{
	_w_head = (_w_head + 1) % kWBuf;
	_wbuf[_w_head] = WSeg{t0, w};

	if (_w_count < kWBuf) {
		_w_count++;
	}
}

Vec3 Controller::integrateW(double ta, double tb) const
{
	Vec3 s{};

	if (!(tb > ta) || _w_count == 0) {
		return s;
	}

	double seg_end = _t_now;

	for (int k = 0; k < _w_count; k++) {
		const WSeg &sg = _wbuf[(_w_head - k + kWBuf) % kWBuf];
		const double a = fmax(sg.t0, ta);
		const double b = fmin(seg_end, tb);

		if (b > a) {
			s += sg.w * (b - a);
		}

		if (sg.t0 <= ta) {
			return s;
		}

		seg_end = sg.t0;
	}

	// interval older than the history: extend the oldest segment backwards
	const WSeg &oldest = _wbuf[(_w_head - _w_count + 1 + kWBuf) % kWBuf];
	const double b = fmin(seg_end, tb);

	if (b > ta) {
		s += oldest.w * (b - ta);
	}

	return s;
}

static inline double clampSym(double x, double lim, bool &clamped)
{
	clamped = false;

	if (x > lim) {
		clamped = true;
		return lim;
	}

	if (x < -lim) {
		clamped = true;
		return -lim;
	}

	return x;
}

double barrierExt(double x, double l, double rho)
{
	const double a = rho * l;

	if (fabs(x) <= a) {
		return x / (l * l - x * x);
	}

	// tangent at |x| = rho l: value rho / (l (1 - rho^2)), slope (l^2 + a^2) / (l^2 - a^2)^2
	const double d = l * l - a * a;
	return copysign(a / d + (l * l + a * a) / (d * d) * (fabs(x) - a), x);
}

void virtualControlExt(double x, double l, double k, double xa, double &alpha, double &dalpha)
{
	if (fabs(x) <= xa) {
		alpha = -k * (l * l - x * x) * x;
		dalpha = -k * (l * l - 3.0 * x * x);
		return;
	}

	const double xs = copysign(xa, x);
	dalpha = -k * (l * l - 3.0 * xa * xa);
	alpha = -k * (l * l - xa * xa) * xs + dalpha * (x - xs);
}

double xiFactorExt(double x, double b, double rho)
{
	const double a = rho * b;

	if (fabs(x) <= a) {
		return b * b - x * x;
	}

	const double f0 = b * b - a * a;
	return f0 * f0 / (f0 + 2.0 * a * (fabs(x) - a));
}

void Controller::control(const Vec3 &p_meas, const Vec3 &Th, const Vec3 &v_used, const Vec3 &U_used,
			 const Reference &ref, Output &o)
{
	const Params &P = _p;
	const Vec3 ez(0.0, 0.0, 1.0);
	uint32_t flags = 0;
	bool c = false;

	// ---------------------------------------------------------------- position (BLF on lp, mv)
	const Vec3 e_p = p_meas - ref.p;
	const Vec3 e_v = v_used - ref.v;
	const Vec3 Dv = (P.comp && P.comp_pos) ? _pos.d() : Vec3{};
	Vec3 eps, alpha, alpha_dot, xi, u;

	for (int i = 0; i < 3; i++) {
		double bp, bv;   // barrier terms eps / (lp^2 - eps^2), e_v / (mv^2 - e_v^2)

		if (P.safe_ext) {
			// safe extension: no clamping; C1 linear continuation of the barrier terms beyond safe_rho of the bounds
			// and of alpha beyond min(safe_rho, 1/sqrt(3)) lp, alpha_dot = (d alpha / d e_p) e_v (flags: as the paper
			// law, |e| >= clamp_ratio of the bound)
			eps(i) = e_p(i);
			flags |= (fabs(e_p(i)) >= P.clamp_ratio * P.lp(i)) ? (SAT_EPS_X << i) : 0u;
			flags |= (fabs(e_v(i)) >= P.clamp_ratio * P.mv(i)) ? (SAT_EV_X << i) : 0u;
			double dalpha;
			virtualControlExt(e_p(i), P.lp(i), P.k(i), fmin(P.safe_rho, 1.0 / sqrt(3.0)) * P.lp(i), alpha(i), dalpha);
			xi(i) = e_v(i) - alpha(i);
			alpha_dot(i) = dalpha * e_v(i);
			bp = barrierExt(e_p(i), P.lp(i), P.safe_rho);
			bv = barrierExt(e_v(i), P.mv(i), P.safe_rho);

		} else {
			eps(i) = clampSym(e_p(i), P.clamp_ratio * P.lp(i), c);
			flags |= c ? (SAT_EPS_X << i) : 0u;
			const double lp2 = P.lp(i) * P.lp(i);
			const double mv2 = P.mv(i) * P.mv(i);
			alpha(i) = -P.k(i) * (lp2 - eps(i) * eps(i)) * eps(i);
			xi(i) = e_v(i) - alpha(i);
			alpha_dot(i) = -P.k(i) * (lp2 - 3.0 * eps(i) * eps(i)) * e_v(i);
			const double evc = clampSym(e_v(i), P.clamp_ratio * P.mv(i), c);
			flags |= c ? (SAT_EV_X << i) : 0u;
			bp = eps(i) / (lp2 - eps(i) * eps(i));
			bv = evc / (mv2 - evc * evc);
		}

		const double Dvc = clampSym(Dv(i), P.D_sat, c);
		flags |= c ? (SAT_DV_X << i) : 0u;

		if (P.xi_barrier) {
			// barrier on xi (bound b): V2 = sum gam/2 log(lp^2 / (lp^2 - eps^2)) + 1/2 sum log(b^2 / (b^2 - xi^2)) with
			// the position term weighted by gam and the damping -xi rho, rho = sigma + sigb xi^2 / (b^2 - xi^2)
			// (sigb = 0: linear; sigb = sigma: sigma b^2 xi / (b^2 - xi^2)) gives
			// dV2/dt = -sum gam k eps^2 - sum rho xi^2 / (b^2 - xi^2)
			// (+ sum xi delta / (b^2 - xi^2) with delta = Dv - Dv_hat); the factor b^2 - xi^2 and the damping term
			// with the safe extension (or xi clamped to clamp_ratio b), flags SAT_EV_* on |xi| >= clamp_ratio b
			const double b2 = P.b(i) * P.b(i);
			double fxi, dxi;

			if (P.safe_ext) {
				fxi = xiFactorExt(xi(i), P.b(i), P.safe_rho);
				// xi^3 / (b^2 - xi^2) = b^2 xi / (b^2 - xi^2) - xi, with the C1 extension of the barrier term
				dxi = P.sigma(i) * xi(i) + P.sigb(i) * (b2 * barrierExt(xi(i), P.b(i), P.safe_rho) - xi(i));

			} else {
				const double xic = clampSym(xi(i), P.clamp_ratio * P.b(i), c);
				fxi = b2 - xic * xic;
				dxi = P.sigma(i) * xi(i) + P.sigb(i) * xic * xic * xic / (b2 - xic * xic);
			}

			flags &= ~(SAT_EV_X << i);
			flags |= (fabs(xi(i)) >= P.clamp_ratio * P.b(i)) ? (SAT_EV_X << i) : 0u;
			u(i) = -Dvc - P.g * ez(i) + ref.a(i) + alpha_dot(i) - dxi - P.gam(i) * fxi * bp;

		} else {
			u(i) = -Dvc - P.g * ez(i) + ref.a(i) + alpha_dot(i) - P.sigma(i) * xi(i) - bp - bv + 0.5 * alpha(i);
		}
	}

	// ---------------------------------------------------------------- saturations of u (paper Sec. IV-D)
	if (u(2) > P.u3_max) {
		u(2) = P.u3_max;
		flags |= SAT_U3;
	}

	const double h = sqrt(u(0) * u(0) + u(1) * u(1));
	const double h_max = tan(P.tilt_max) * (-u(2));

	if (h > h_max) {
		u(0) *= h_max / h;
		u(1) *= h_max / h;
		flags |= SAT_TILT;
	}

	double nu = u.norm();

	if (P.m * nu > P.T_max) {
		const double a_max = P.T_max / P.m;

		if (P.sat_vprio && -u(2) < a_max) {
			// keep u_3, reduce the horizontal part to fit |u| = T_max / m
			const double h_fit = sqrt(a_max * a_max - u(2) * u(2));
			const double h_now = sqrt(u(0) * u(0) + u(1) * u(1));
			u(0) *= h_fit / h_now;
			u(1) *= h_fit / h_now;

		} else {
			u *= a_max / nu;
		}

		nu = a_max;
		flags |= SAT_TMAX;
	}

	// ---------------------------------------------------------------- allocation (supplementary Sec. II)
	o.T = P.m * nu;
	const Vec3 Rd3 = -u / nu;
	Vec3 Thd;

	if (P.tilt_meas_yaw == 2) {
		// roll and pitch that point the body z axis exactly along Rd3 at the measured heading psi (optionally
		// low-passed, tilt_yaw_tc) (ZYX: Rz(-psi) R e3 = (c_phi s_theta, -s_phi, c_phi c_theta))
		const double cps = cos(_psi_alloc), sps = sin(_psi_alloc);
		const Vec3 b(cps * Rd3(0) + sps * Rd3(1), -sps * Rd3(0) + cps * Rd3(1), Rd3(2));
		Thd = Vec3(asin(fmax(-1.0, fmin(1.0, -b(1)))), atan2(b(0), b(2)), P.psi_d);

	} else {
		// supplementary Sec. II: Rd from Rd3 and the heading vector x_d = (cos psi_d, sin psi_d, 0), or (mode 1)
		// x_c at the measured heading, so that a heading error does not rotate the horizontal thrust; in
		// mode 1 the yaw loop tracks psi_d separately
		const double psi_c = (P.tilt_meas_yaw == 1) ? _psi_alloc : P.psi_d;
		const Vec3 xd(cos(psi_c), sin(psi_c), 0.0);
		Vec3 Rd2 = Rd3.cross(xd);
		const double n2 = Rd2.norm();
		Rd2 = (n2 > 1e-9) ? Vec3(Rd2 / n2) : Vec3(0.0, 1.0, 0.0);
		const Vec3 Rd1 = Rd2.cross(Rd3);
		Thd = Vec3(atan2(Rd2(2), Rd3(2)), asin(fmax(-1.0, fmin(1.0, -Rd1(2)))), atan2(Rd1(1), Rd1(0)));

		if (P.tilt_meas_yaw == 1) {
			// yaw of the construction at psi_d (the paper's yaw setpoint), roll/pitch at the measured heading
			const Vec3 xd0(cos(P.psi_d), sin(P.psi_d), 0.0);
			Vec3 R2 = Rd3.cross(xd0);
			const double m2 = R2.norm();
			R2 = (m2 > 1e-9) ? Vec3(R2 / m2) : Vec3(0.0, 1.0, 0.0);
			const Vec3 R1 = R2.cross(Rd3);
			Thd(2) = atan2(R1(1), R1(0));
		}
	}

	// psi_d continuous with the (unwrapped) filter state
	Thd(2) = _filt.x()(2) + wrapPi(Thd(2) - _filt.x()(2));

	// ---------------------------------------------------------------- command filter outputs
	const Vec3 Thf = _filt.x();
	const Vec3 dThf = _filt.dx();
	const Vec3 ddThf = _filt.ddx(Thd);

	// ---------------------------------------------------------------- attitude (BLF on lT)
	Vec3 eta_raw = Th - Thf;
	eta_raw(2) = wrapPi(eta_raw(2));
	const Vec3 DU(P.comp && P.comp_att[0] ? _att.d()(0) : 0.0, P.comp && P.comp_att[1] ? _att.d()(1) : 0.0,
		      P.comp && P.comp_att[2] ? _att.d()(2) : 0.0);
	// f(Upsilon) of the paper model; with the exact map the gyroscopic terms are cancelled by the map itself
	const Vec3 fU = (P.exact_map && !P.exmap_f) ? Vec3{} : fUpsilon(U_used, P.J);
	Vec3 eta, beta, beta_dot, e_U, zeta, Jt;

	for (int i = 0; i < 3; i++) {
		eta(i) = clampSym(eta_raw(i), P.clamp_ratio * P.lT(i), c);
		flags |= c ? (SAT_ETA_R << i) : 0u;
		const double lT2 = P.lT(i) * P.lT(i);
		beta(i) = -P.kap(i) * (lT2 - eta(i) * eta(i)) * eta(i);
		e_U(i) = U_used(i) - dThf(i);
		zeta(i) = e_U(i) - beta(i);
		beta_dot(i) = -P.kap(i) * (lT2 - 3.0 * eta(i) * eta(i)) * e_U(i);
		const double DUc = clampSym(DU(i), P.D_sat, c);
		flags |= c ? (SAT_DU_R << i) : 0u;
		Jt(i) = -DUc - fU(i) + ddThf(i) + beta_dot(i) - P.mu(i) * zeta(i) - eta(i) / (lT2 - eta(i) * eta(i));
	}

	// Jt = nu: desired Euler-angle acceleration of the paper's law; torque through tau = J nu (paper) or the
	// exact rigid-body map (BLF_EXACT_MAP)
	o.tau = P.exact_map ? torqueFromEulerAccel(Jt, Th, U_used, P.J) : Vec3(P.J.emult(Jt));

	// ---------------------------------------------------------------- outputs
	o.Theta = Th;
	o.e_p = e_p;
	o.e_v_hat = e_v;
	o.alpha = alpha;
	o.alpha_dot = alpha_dot;
	o.xi_hat = xi;
	o.u = u;
	o.Theta_d = Thd;
	o.Theta_f = Thf;
	o.dTheta_f = dThf;
	o.ddTheta_f = ddThf;
	o.eta = eta_raw;
	o.beta = beta;
	o.beta_dot = beta_dot;
	o.e_U_hat = e_U;
	o.zeta_hat = zeta;
	o.Jinv_tau = Jt;
	o.v_used = v_used;
	o.Upsilon_used = U_used;
	o.sat_flags = flags;
}

Output Controller::step(const Measurements &meas, const Reference &ref)
{
	Output o{};

	if (!_engaged) {
		return o;
	}

	const double t = meas.t;
	const double dt = t - _t_prev;
	const Vec3 ez(0.0, 0.0, 1.0);

	// psi continuous (measurement)
	Vec3 Th = meas.Theta;
	Th(2) = _psi_prev + wrapPi(Th(2) - _psi_prev);

	// heading for the roll/pitch setpoints (tilt_meas_yaw): measured, optionally low-passed
	if (_p.tilt_yaw_tc > 0.0 && dt > 0.0) {
		_psi_alloc = Th(2) + (_psi_alloc - Th(2)) * exp(-dt / _p.tilt_yaw_tc);

	} else {
		_psi_alloc = Th(2);
	}

	if (!_legacy) {
		if (dt > 0.0) {
			// inputs applied over [t_prev, t): the setpoint of the previous step (after the allocator if
			// known) through the first-order motor model; exact average over the interval
			const double T_in = meas.applied_valid ? meas.T_applied : _T_cmd;
			const Vec3 tau_in = meas.applied_valid ? meas.tau_applied : _tau_cmd;
			// per channel: T, tau_x, tau_y with tau_mot; tau_z with tau_mot_yaw
			auto lag = [dt](double tc, double in, double &state) {
				if (!(tc > 0.0)) {
					state = in;
					return in;
				}

				const double a = exp(-dt / tc);
				const double avg = in + (state - in) * tc * (1.0 - a) / dt;
				state = in + (state - in) * a;
				return avg;
			};
			const double tc_yaw = (_p.tau_mot_yaw >= 0.0) ? _p.tau_mot_yaw : _p.tau_mot;
			const double T_avg = lag(_p.tau_mot, T_in, _T_m);
			const Vec3 tau_avg(lag(_p.tau_mot, tau_in(0), _tau_m(0)), lag(_p.tau_mot, tau_in(1), _tau_m(1)),
					   lag(tc_yaw, tau_in(2), _tau_m(2)));

			// attitude EHGO input: paper model f(U) + J^-1 tau, or the exact map (same model as the law), so
			// that DU_hat estimates only the external disturbance
			const Vec3 wa = _p.exact_map ? eulerAccelFromTorque(tau_avg, _Th_prev, _att.ydot(), _p.J)
					: Vec3(fUpsilon(_att.ydot(), _p.J) + tau_avg.edivide(_p.J));
			const Vec3 wv = ez * _p.g - rotZYX(_Th_prev) * ez * (T_avg / _p.m);
			pushW(_t_prev, wv);
			_t_now = t;

			// attitude EHGO: predict over [t_prev, t), correct with Theta(t)
			_att.update(Th, wa, dt);
		}

		// position EHGO: only when a new sample arrives, T = time since the previous sample,
		// w averaged over that interval
		if (meas.new_position) {
			_p_held = meas.p;

			if (meas.t_position > _t_pos) {
				const double T = meas.t_position - _t_pos;
				const Vec3 wav = integrateW(_t_pos, meas.t_position) / T;
				_pos.update(meas.p, wav, T);
				_t_pos = meas.t_position;
				o.T_pos_update = T;
			}
		}

		if (_hold_d) {
			_pos.setD(Vec3{});
			_att.setD(Vec3{});
		}

		// between samples: v_hat + int (w + Dv_hat) dt since the last sample
		const Vec3 v_pred = _pos.ydot() + integrateW(_t_pos, t) + _pos.d() * (t - _t_pos);
		const Vec3 v_used = _p.of ? v_pred : meas.v;
		const Vec3 U_used = _p.of ? _att.ydot() : meas.Upsilon;

		// position used by the law: last sample, optionally propagated with the velocity used by the law
		// (trapezoidal integration, restarted at every sample)
		if (o.T_pos_update > 0.0) {
			_p_pred = _p_held;
			_t_pred = _t_pos;
			_v_pred_prev = _p.of ? _pos.ydot() : meas.v;
		}

		if (t > _t_pred) {
			_p_pred += (_v_pred_prev + v_used) * (0.5 * (t - _t_pred));
			_t_pred = t;
		}

		_v_pred_prev = v_used;
		const Vec3 p_used = _p.p_pred ? _p_pred : _p_held;

		o.p_hat = _pos.y();
		o.v_hat = _pos.ydot();
		o.Dv_hat = _pos.d();
		o.Theta_hat = _att.y();
		o.Upsilon_hat = _att.ydot();
		o.DU_hat = _att.d();
		o.T_model = _T_m;
		o.tau_model = _tau_m;

		control(p_used, Th, v_used, U_used, ref, o);

		_filt.update(o.Theta_d, dt > 0.0 ? dt : _Ts);
		_T_cmd = o.T;
		_tau_cmd = o.tau;

	} else {
		// sdsim.py ordering: law with the estimates of the previous step, then motor model with the
		// current command, then the EHGO updates (position: held sample, at the end of its interval)
		if (meas.new_position) {
			_p_held = meas.p;
		}

		const Vec3 v_pred = (_tsince > 0.0) ? Vec3(_pos.ydot() + _wacc + _pos.d() * _tsince) : _pos.ydot();
		const Vec3 v_used = _p.of ? v_pred : meas.v;
		const Vec3 U_used = _p.of ? _att.ydot() : meas.Upsilon;

		o.p_hat = _pos.y();
		o.v_hat = _pos.ydot();
		o.Dv_hat = _pos.d();
		o.Theta_hat = _att.y();
		o.Upsilon_hat = _att.ydot();
		o.DU_hat = _att.d();

		control(_p_held, Th, v_used, U_used, ref, o);

		const double a = (_p.tau_mot > 0.0) ? exp(-_Ts / _p.tau_mot) : 0.0;
		_T_m = a * _T_m + (1.0 - a) * o.T;
		_tau_m = _tau_m * a + o.tau * (1.0 - a);
		o.T_model = _T_m;
		o.tau_model = _tau_m;

		const Vec3 wv = ez * _p.g - rotZYX(Th) * ez * (_T_m / _p.m);
		const Vec3 wa = fUpsilon(_att.ydot(), _p.J) + _tau_m.edivide(_p.J);
		_wacc += wv * _Ts;
		_tsince += _Ts;

		if (meas.legacy_position_update) {
			const Vec3 wav = _wacc / _tsince;
			_pos.update(_p_held, wav, _Tsp);
			_wacc.zero();
			_tsince = 0.0;
			o.T_pos_update = _Tsp;
		}

		_att.update(Th, wa, _Ts);

		if (_hold_d) {
			_pos.setD(Vec3{});
			_att.setD(Vec3{});
		}

		_filt.update(o.Theta_d, _Ts);
		_T_cmd = o.T;
		_tau_cmd = o.tau;
	}

	_t_prev = t;
	_psi_prev = Th(2);
	_Th_prev = Th;
	return o;
}

} // namespace blf
