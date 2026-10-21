// Host simulator of blf_control: the controller is the PX4 module's own BlfCore.cpp.
//
// plant=paper : sampled-data scheme of spec/.../sim_python/sdsim.py (Euler-rate model of the paper,
//               first-order actuators, RK4 1e-4 s) -> validation against reference_sd.csv
// plant=ideal : model (1), (3) of the journal paper (exact rigid-body dynamics in Euler coordinates), ideal
//               actuators, exact samples of p and Theta, disturbances (35) of the paper (Dv over 4.34 kg),
//               reference of S1; starts on the reference (ic=ref) or in hover 0.6 m below it (ic=hover)
// plant=x500  : rigid body with body rates (quaternion), 4 rotors of the Gazebo x500 (first-order
//               rotor speed 12.5/25 ms, thrust k w^2, drag torque km T, rotor drag), PX4 control
//               allocator (pseudo-inverse + sequential desaturation, airmode off), linear ESC mapping
//               (THR_MDL_FAC = 1), actuator transport delay, disturbances of scenario S1 at the CoM.
//
// usage: blf_sim key=value ...   (see Cfg below); prints one JSON line with metrics,
//        csv=<file> writes the time series.

#include "BlfCore.hpp"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <map>
#include <random>
#include <string>
#include <vector>

using blf::Vec3;
using blf::Dcm;

static constexpr double kPi = 3.14159265358979323846;

struct Cfg {
	std::string plant{"x500"};
	bool legacy{false};
	double Ts{1e-3}, Tsp{1e-2}, dt{1e-4};
	double tf{6.0};
	double t_pre{3.0};           // x500: hover before the scenario [s]
	double taum_act{0.02};       // paper plant: actuator time constant [s]
	double delay{0.002};         // x500: actuator transport delay [s]
	double scale{1.0};           // disturbance scale (BLF_DIST_SCALE)
	bool dist{true};
	double gyro_cutoff{40.0};    // x500: IMU_GYRO_CUTOFF (state feedback only) [Hz]
	double pos_noise{0.0};       // x500: position noise std [m]
	double att_noise{0.0};       // x500: attitude noise std [rad]
	bool ca_fb{true};            // applied wrench from the allocator output
	bool wf_yaw_set{false};
	int dmask{63};               // disturbance components: 1 Dv1, 2 Dv2, 4 Dv3, 8 DU1, 16 DU2, 32 DU3
	double yaw_tc{0.0035};
	double pos_delay{0.0};       // x500: delay of the position/velocity measurement [s]
	double ekf_err{0.0};         // x500: RMS of an EKF-like colored position error [m] (per axis)
	double ekf_bw{1.0};          // its bandwidth [Hz] (second-order low-pass of white noise)
	int seed{1};
	bool exact_map_set{false};
	bool tilt_meas_yaw_set{false};
	double kT{8.54858e-06};       // x500: rotor thrust constant (8.54858e-6: stock x500, T/W 1.69)       // x500: yaw torque = first-order lag of the allocated yaw torque (identified in SITL)
	double Tmax_frac{1.0};       // x500: T_max as a fraction of the maximum thrust
	std::string ic{"ref"};       // ideal: initial condition (ref: on the reference; hover: at rest, 0.6 m below it)
	std::string csv;
	int csv_every{1};
	blf::Params P{};
};

static std::vector<double> parseList(const std::string &s)
{
	std::vector<double> v;
	size_t i = 0;

	while (i < s.size()) {
		size_t j = s.find(',', i);

		if (j == std::string::npos) { j = s.size(); }

		v.push_back(atof(s.substr(i, j - i).c_str()));
		i = j + 1;
	}

	return v;
}

static Vec3 v3(const std::string &s)
{
	auto v = parseList(s);

	if (v.size() == 1) { return Vec3(v[0], v[0], v[0]); }

	if (v.size() != 3) { fprintf(stderr, "bad vector %s\n", s.c_str()); exit(2); }

	return Vec3(v[0], v[1], v[2]);
}

static void parseArgs(int argc, char **argv, Cfg &c)
{
	for (int i = 1; i < argc; i++) {
		std::string a(argv[i]);
		size_t e = a.find('=');

		if (e == std::string::npos) { fprintf(stderr, "bad arg %s\n", argv[i]); exit(2); }

		std::string k = a.substr(0, e), v = a.substr(e + 1);
		blf::Params &P = c.P;

		if (k == "plant") { c.plant = v; }
		else if (k == "legacy") { c.legacy = atoi(v.c_str()); }
		else if (k == "Ts") { c.Ts = atof(v.c_str()); }
		else if (k == "Tsp") { c.Tsp = atof(v.c_str()); }
		else if (k == "dt") { c.dt = atof(v.c_str()); }
		else if (k == "tf") { c.tf = atof(v.c_str()); }
		else if (k == "t_pre") { c.t_pre = atof(v.c_str()); }
		else if (k == "taum_act") { c.taum_act = atof(v.c_str()); }
		else if (k == "delay") { c.delay = atof(v.c_str()); }
		else if (k == "scale") { c.scale = atof(v.c_str()); }
		else if (k == "dist") { c.dist = atoi(v.c_str()); }
		else if (k == "gyro_cutoff") { c.gyro_cutoff = atof(v.c_str()); }
		else if (k == "pos_noise") { c.pos_noise = atof(v.c_str()); }
		else if (k == "att_noise") { c.att_noise = atof(v.c_str()); }
		else if (k == "ca_fb" || k == "obs_alloc") { c.ca_fb = atoi(v.c_str()); }
		else if (k == "ic") { c.ic = v; }
		else if (k == "csv") { c.csv = v; }
		else if (k == "csv_every") { c.csv_every = atoi(v.c_str()); }
		else if (k == "m") { P.m = atof(v.c_str()); }
		else if (k == "J") { P.J = v3(v); }
		else if (k == "g") { P.g = atof(v.c_str()); }
		else if (k == "lp") { P.lp = v3(v); }
		else if (k == "mv") { P.mv = v3(v); }
		else if (k == "lT") { P.lT = v3(v); }
		else if (k == "k") { P.k = v3(v); }
		else if (k == "sig") { P.sigma = v3(v); }
		else if (k == "kap") { P.kap = v3(v); }
		else if (k == "mu") { P.mu = v3(v); }
		else if (k == "wf") { P.wf = atof(v.c_str()); if (!c.wf_yaw_set) { P.wf_yaw = P.wf; } }
		else if (k == "wf_yaw") { P.wf_yaw = atof(v.c_str()); c.wf_yaw_set = true; }
		else if (k == "vmax") { P.flt_vmax = atof(v.c_str()); }
		else if (k == "amax") { P.flt_amax = v3(v); }
		else if (k == "Tmax_frac") { c.Tmax_frac = atof(v.c_str()); }
		else if (k == "dmask") { c.dmask = atoi(v.c_str()); }
		else if (k == "vprio") { P.sat_vprio = atoi(v.c_str()); }
		else if (k == "ppred") { P.p_pred = atoi(v.c_str()); }
		else if (k == "eps_a") { P.eps_a = atof(v.c_str()); }
		else if (k == "eps_b") { P.eps_b = atof(v.c_str()); }
		else if (k == "abar") { P.abar = v3(v); }
		else if (k == "bbar") { P.bbar = v3(v); }
		else if (k == "Dsat") { P.D_sat = atof(v.c_str()); }
		else if (k == "tilt") { P.tilt_max = atof(v.c_str()) * kPi / 180.0; }
		else if (k == "u3") { P.u3_max = atof(v.c_str()); }
		else if (k == "Tmax") { P.T_max = atof(v.c_str()); }
		else if (k == "tau_mot") { P.tau_mot = atof(v.c_str()); }
		else if (k == "tau_mot_yaw") { P.tau_mot_yaw = atof(v.c_str()); }
		else if (k == "yaw_tc") { c.yaw_tc = atof(v.c_str()); }
		else if (k == "pos_delay") { c.pos_delay = atof(v.c_str()); }
		else if (k == "ekf_err") { c.ekf_err = atof(v.c_str()); }
		else if (k == "ekf_bw") { c.ekf_bw = atof(v.c_str()); }
		else if (k == "seed") { c.seed = atoi(v.c_str()); }
		else if (k == "comp") { P.comp = atoi(v.c_str()); }
		else if (k == "exact_map") { P.exact_map = atoi(v.c_str()); c.exact_map_set = true; }
		else if (k == "tilt_meas_yaw") { P.tilt_meas_yaw = atoi(v.c_str()); c.tilt_meas_yaw_set = true; }
		else if (k == "tilt_yaw_tc") { P.tilt_yaw_tc = atof(v.c_str()); }
		else if (k == "safe_ext") { P.safe_ext = atoi(v.c_str()); }
		else if (k == "safe_rho") { P.safe_rho = atof(v.c_str()); }
		else if (k == "xi_barrier") { P.xi_barrier = atoi(v.c_str()); }
		else if (k == "b") { P.b = v3(v); }
		else if (k == "gam") { P.gam = v3(v); }
		else if (k == "sigb") { P.sigb = v3(v); }
		else if (k == "exmap_f") { P.exmap_f = atoi(v.c_str()); }
		else if (k == "kT") { c.kT = atof(v.c_str()); }
		else if (k == "of") { P.of = atoi(v.c_str()); }
		else { fprintf(stderr, "unknown key %s\n", k.c_str()); exit(2); }
	}
}

// ------------------------------------------------------------------------------------------ scenario S1

static void refS1(double t, Vec3 &pd, Vec3 &vd, Vec3 &ad)
{
	// fastsim.ref(): p_d = (0.4 t, 0.4 sin(pi t), -0.6 cos(pi t))
	pd = Vec3(0.4 * t, 0.4 * sin(kPi * t), -0.6 * cos(kPi * t));
	vd = Vec3(0.4, 0.4 * kPi * cos(kPi * t), 0.6 * kPi * sin(kPi * t));
	ad = Vec3(0.0, -0.4 * kPi * kPi * sin(kPi * t), 0.6 * kPi * kPi * cos(kPi * t));
}

// paper disturbances: Dv in newtons of the 4.34 kg vehicle, DU in rad/s^2 (fastsim.dist)
static void distPaper(double t, Vec3 &Dv_N, Vec3 &DU)
{
	const double r = 3.0 * t + 3.15 * kPi;
	const double d2 = exp(-(t - 3.51) * (t - 3.51) / (2.0 * 0.4 * 0.4)) * 40.0 * cos(r)
			  / sqrt(0.09 * 0.09 * sin(r) * sin(r) + cos(r) * cos(r));
	Dv_N = Vec3(1.8 * sin(t), d2, 1.4 * cos(t));
	DU = Vec3(1.8 * cos(t), 0.5 * sin(t) + 0.5, 2.3 * sin(t));
}

// ------------------------------------------------------------------------------------------ metrics

struct Metrics {
	int n{0}, n1{0};
	double sum_ep2_1{0}, max_ep_1{0}, max_ep_all{0};
	Vec3 max_ep{}, max_ev{}, max_eT{}, max_xi{}, max_alpha{};
	double sum_eT2_1{0};
	Vec3 tv_tau{};          // total variation of tau over the window [N m]
	double tv_T{0};
	Vec3 max_tau{};
	double max_T{0}, sum_T2{0};
	Vec3 sum_tau2{};
	int n_sat_u{0}, n_sat_alloc{0}, n_sat_any{0};
	Vec3 prev_tau{};
	double prev_T{0};
	bool have_prev{false};
	bool diverged{false};
	double t_fail{-1};
};

static void accum(Metrics &M, double t, const Vec3 &ep, const Vec3 &ev, const Vec3 &eT, double T, const Vec3 &tau,
		  uint32_t flags, bool alloc_sat)
{
	M.n++;

	for (int i = 0; i < 3; i++) {
		M.max_ep(i) = fmax(M.max_ep(i), fabs(ep(i)));
		M.max_ev(i) = fmax(M.max_ev(i), fabs(ev(i)));
		M.max_eT(i) = fmax(M.max_eT(i), fabs(eT(i)));
		M.max_tau(i) = fmax(M.max_tau(i), fabs(tau(i)));
		M.sum_tau2(i) += tau(i) * tau(i);
	}

	M.max_T = fmax(M.max_T, T);
	M.sum_T2 += T * T;
	M.max_ep_all = fmax(M.max_ep_all, ep.norm());

	if (t > 1.0) {
		M.n1++;
		M.sum_ep2_1 += ep.norm_squared();
		M.max_ep_1 = fmax(M.max_ep_1, ep.norm());
		M.sum_eT2_1 += eT.norm_squared();
	}

	if (M.have_prev) {
		for (int i = 0; i < 3; i++) { M.tv_tau(i) += fabs(tau(i) - M.prev_tau(i)); }

		M.tv_T += fabs(T - M.prev_T);
	}

	M.prev_tau = tau;
	M.prev_T = T;
	M.have_prev = true;
	const uint32_t u_mask = blf::SAT_U3 | blf::SAT_TILT | blf::SAT_TMAX | (7u << 9) | (7u << 12);
	M.n_sat_u += (flags & u_mask) ? 1 : 0;
	M.n_sat_alloc += alloc_sat ? 1 : 0;
	M.n_sat_any += ((flags & (u_mask | (0x1FFu))) || alloc_sat) ? 1 : 0;
}

static void printMetrics(const Metrics &M, const Cfg &c, double t_end)
{
	const blf::Params &P = c.P;
	const double rms = M.n1 ? sqrt(M.sum_ep2_1 / M.n1) : 1e9;
	const double rmsT = M.n1 ? sqrt(M.sum_eT2_1 / M.n1) : 1e9;
	const double dur = fmax(t_end, 1e-3);
	printf("{\"ok\":%d,\"t_end\":%.4f,\"rms_ep\":%.6f,\"max_ep\":%.6f,\"max_ep_all\":%.6f,\"rms_eT\":%.6f,",
	       M.diverged ? 0 : 1, t_end, rms, M.max_ep_1, M.max_ep_all, rmsT);
	printf("\"r_ep\":[%.4f,%.4f,%.4f],\"r_ev\":[%.4f,%.4f,%.4f],\"r_eT\":[%.4f,%.4f,%.4f],",
	       M.max_ep(0) / P.lp(0), M.max_ep(1) / P.lp(1), M.max_ep(2) / P.lp(2),
	       M.max_ev(0) / P.mv(0), M.max_ev(1) / P.mv(1), M.max_ev(2) / P.mv(2),
	       M.max_eT(0) / P.lT(0), M.max_eT(1) / P.lT(1), M.max_eT(2) / P.lT(2));
	printf("\"max_xi\":[%.4f,%.4f,%.4f],\"max_alpha\":[%.4f,%.4f,%.4f],\"max_ev\":[%.4f,%.4f,%.4f],",
	       M.max_xi(0), M.max_xi(1), M.max_xi(2), M.max_alpha(0), M.max_alpha(1), M.max_alpha(2),
	       M.max_ev(0), M.max_ev(1), M.max_ev(2));
	printf("\"tv_tau\":[%.4f,%.4f,%.4f],\"tv_T\":%.4f,\"max_tau\":[%.4f,%.4f,%.4f],\"rms_tau\":[%.4f,%.4f,%.4f],",
	       M.tv_tau(0) / dur, M.tv_tau(1) / dur, M.tv_tau(2) / dur, M.tv_T / dur,
	       M.max_tau(0), M.max_tau(1), M.max_tau(2),
	       sqrt(M.sum_tau2(0) / fmax(M.n, 1)), sqrt(M.sum_tau2(1) / fmax(M.n, 1)), sqrt(M.sum_tau2(2) / fmax(M.n, 1)));
	printf("\"max_T\":%.4f,\"rms_T\":%.4f,\"sat_u\":%.5f,\"sat_alloc\":%.5f,\"sat_any\":%.5f}\n",
	       M.max_T, sqrt(M.sum_T2 / fmax(M.n, 1)), (double)M.n_sat_u / fmax(M.n, 1),
	       (double)M.n_sat_alloc / fmax(M.n, 1), (double)M.n_sat_any / fmax(M.n, 1));
}

// ------------------------------------------------------------------------------------------ paper plant (sdsim)

static void paperRhs(const double *x, double t, double Tact, const Vec3 &tauact, const Cfg &c, double *dx)
{
	const blf::Params &P = c.P;
	Vec3 DvN, DU;
	distPaper(t, DvN, DU);
	const Vec3 Dv = DvN / P.m;   // sv = 1/m
	const Vec3 th(x[6], x[7], x[8]);
	const Vec3 U(x[9], x[10], x[11]);
	const Dcm R = blf::rotZYX(th);
	const Vec3 acc = Vec3(0, 0, P.g) - Vec3(R(0, 2), R(1, 2), R(2, 2)) * (Tact / P.m) + Dv;
	const Vec3 dU = blf::fUpsilon(U, P.J) + tauact.edivide(P.J) + DU;

	for (int i = 0; i < 3; i++) {
		dx[i] = x[3 + i];
		dx[3 + i] = acc(i);
		dx[6 + i] = U(i);
		dx[9 + i] = dU(i);
	}
}

static int runPaper(Cfg &c)
{
	blf::Params &P = c.P;
	blf::Controller ctl;

	if (!ctl.setParams(P)) { fprintf(stderr, "invalid parameters\n"); return 2; }

	const int nc = (int)lround(c.Ts / c.dt);
	const int nsp = (int)lround(c.Tsp / c.Ts);
	ctl.setLegacyOrdering(c.legacy, c.Ts, c.Tsp);

	double x[12] = {0};
	x[6] = 9.28 * kPi / 180.0; x[7] = 8.55 * kPi / 180.0; x[8] = 10.0 * kPi / 180.0;
	ctl.reset(0.0, Vec3(0, 0, 0), Vec3(x[6], x[7], x[8]), P.m * P.g);
	ctl.resetAttitudeObserver(Vec3{}, Vec3{}, Vec3{});   // sdsim: za = 0

	double Tact = P.m * P.g, Tcmd = P.m * P.g;
	Vec3 tauact{}, taucmd{};
	const double am = c.taum_act > 0 ? exp(-c.dt / c.taum_act) : 0.0;
	Vec3 ypos(0, 0, 0);
	FILE *f = c.csv.empty() ? nullptr : fopen(c.csv.c_str(), "w");

	if (f) { fprintf(f, "t,ep1,ep2,ep3,ev1,ev2,ev3,eT1,eT2,eT3,T,tau1,tau2,tau3,Dvh1,Dvh2,Dvh3,p1,p2,p3\n"); }

	Metrics M;
	const long N = lround(c.tf / c.dt);
	double t_end = 0;

	for (long n = 0; n < N; n++) {
		const double t = n * c.dt;
		bool new_pos = false;

		if (n % (nc * nsp) == 0) { ypos = Vec3(x[0], x[1], x[2]); new_pos = true; }

		if (n % nc == 0) {
			Vec3 pd, vd, ad;
			refS1(t, pd, vd, ad);
			blf::Measurements m;
			m.t = t;
			m.Theta = Vec3(x[6], x[7], x[8]);
			m.new_position = new_pos;
			m.t_position = t;
			m.p = ypos;
			m.v = Vec3(x[3], x[4], x[5]);
			m.Upsilon = Vec3(x[9], x[10], x[11]);
			m.legacy_position_update = ((n + nc) % (nc * nsp) == 0);
			blf::Reference r{pd, vd, ad};
			const blf::Output o = ctl.step(m, r);
			Tcmd = o.T;
			taucmd = o.tau;
			const Vec3 ep = Vec3(x[0], x[1], x[2]) - pd;
			const Vec3 ev = Vec3(x[3], x[4], x[5]) - vd;
			const Vec3 Thf = ctl.filterState();
			const Vec3 eT = Vec3(x[6], x[7], x[8]) - Thf;
			accum(M, t, ep, ev, eT, Tcmd, taucmd, o.sat_flags, false);
			t_end = t;

			if (f && ((n / nc) % c.csv_every == 0)) {
				fprintf(f, "%.6f,%.9e,%.9e,%.9e,%.9e,%.9e,%.9e,%.9e,%.9e,%.9e,%.9e,%.9e,%.9e,%.9e,%.9e,%.9e,%.9e,%.9e,%.9e,%.9e\n",
					t, ep(0), ep(1), ep(2), ev(0), ev(1), ev(2), eT(0), eT(1), eT(2), Tcmd, taucmd(0), taucmd(1), taucmd(2),
					o.Dv_hat(0), o.Dv_hat(1), o.Dv_hat(2), x[0], x[1], x[2]);
			}
		}

		if (c.taum_act > 0) {
			Tact = am * Tact + (1 - am) * Tcmd;
			tauact = tauact * am + taucmd * (1 - am);

		} else {
			Tact = Tcmd;
			tauact = taucmd;
		}

		double k1[12], k2[12], k3[12], k4[12], xt[12];
		paperRhs(x, t, Tact, tauact, c, k1);

		for (int i = 0; i < 12; i++) { xt[i] = x[i] + 0.5 * c.dt * k1[i]; }

		paperRhs(xt, t + 0.5 * c.dt, Tact, tauact, c, k2);

		for (int i = 0; i < 12; i++) { xt[i] = x[i] + 0.5 * c.dt * k2[i]; }

		paperRhs(xt, t + 0.5 * c.dt, Tact, tauact, c, k3);

		for (int i = 0; i < 12; i++) { xt[i] = x[i] + c.dt * k3[i]; }

		paperRhs(xt, t + c.dt, Tact, tauact, c, k4);

		bool finite = true;

		for (int i = 0; i < 12; i++) {
			x[i] += c.dt / 6.0 * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]);
			finite = finite && std::isfinite(x[i]);
		}

		if (!finite) { M.diverged = true; break; }
	}

	if (f) { fclose(f); }

	printMetrics(M, c, t_end);
	return 0;
}

// ------------------------------------------------------------------------------------------ ideal plant

// journal paper disturbances (35): Dv over the 4.34 kg vehicle, DU as Euler accelerations, scaled by s
static void distJournal(double t, double s, Vec3 &Dv, Vec3 &DU)
{
	Vec3 DvN;
	distPaper(t, DvN, DU);
	Dv = DvN * (s / 4.34);
	DU = DU * s;
}

// model (1), (3): x = (p, v, Theta, Upsilon)
static void idealRhs(const double *x, double t, double T, const Vec3 &tau, const Cfg &c, double *dx)
{
	const blf::Params &P = c.P;
	Vec3 Dv, DU;
	distJournal(t, c.scale, Dv, DU);
	const Vec3 th(x[6], x[7], x[8]);
	const Vec3 U(x[9], x[10], x[11]);
	const Dcm R = blf::rotZYX(th);
	const Vec3 acc = Vec3(0, 0, P.g) - Vec3(R(0, 2), R(1, 2), R(2, 2)) * (T / P.m) + Dv;
	const Vec3 w = blf::bodyRates(th, U);
	const Vec3 Jw = P.J.emult(w);
	const Vec3 wdot = (tau - w.cross(Jw)).edivide(P.J);
	const Vec3 dU = blf::eulerRates(th, wdot - blf::wdotTimesU(th, U)) + DU;

	for (int i = 0; i < 3; i++) {
		dx[i] = x[3 + i];
		dx[3 + i] = acc(i);
		dx[6 + i] = U(i);
		dx[9 + i] = dU(i);
	}
}

static int runIdeal(Cfg &c)
{
	blf::Params &P = c.P;
	blf::Controller ctl;

	if (!ctl.setParams(P)) { fprintf(stderr, "invalid parameters\n"); return 2; }

	const int nc = (int)lround(c.Ts / c.dt);
	const int nsp = (int)lround(c.Tsp / c.Ts);
	ctl.setLegacyOrdering(false, c.Ts, c.Tsp);

	double x[12] = {0};
	Vec3 pd, vd, ad;
	refS1(0.0, pd, vd, ad);

	if (c.ic == "ref") {
		for (int i = 0; i < 3; i++) { x[i] = pd(i); x[3 + i] = vd(i); }

	} else {
		x[2] = pd(2) + 0.6;
	}

	ctl.reset(0.0, Vec3(x[0], x[1], x[2]), Vec3(x[6], x[7], x[8]), P.m * P.g);
	ctl.resetPositionObserver(Vec3(x[0], x[1], x[2]), Vec3(x[3], x[4], x[5]), Vec3{});

	double T = P.m * P.g;
	Vec3 tau{};
	Vec3 ypos(x[0], x[1], x[2]);
	FILE *f = c.csv.empty() ? nullptr : fopen(c.csv.c_str(), "w");

	if (f) {
		fprintf(f, "t,ep1,ep2,ep3,ev1,ev2,ev3,xi1,xi2,xi3,eT1,eT2,eT3,th1,th2,th3,thd1,thd2,thd3,thf1,thf2,thf3,"
			"Dv1,Dv2,Dv3,Dvh1,Dvh2,Dvh3,DU1,DU2,DU3,DUh1,DUh2,DUh3,T,tau1,tau2,tau3,mis,flags\n");
	}

	Metrics M;
	const long N = lround(c.tf / c.dt);
	double t_end = 0;

	for (long n = 0; n < N; n++) {
		const double t = n * c.dt;
		bool new_pos = false;

		if (n % (nc * nsp) == 0) { ypos = Vec3(x[0], x[1], x[2]); new_pos = true; }

		if (n % nc == 0) {
			refS1(t, pd, vd, ad);
			blf::Measurements m;
			m.t = t;
			m.Theta = Vec3(x[6], x[7], x[8]);
			m.new_position = new_pos;
			m.t_position = t;
			m.p = ypos;
			m.v = Vec3(x[3], x[4], x[5]);
			m.Upsilon = Vec3(x[9], x[10], x[11]);
			blf::Reference r{pd, vd, ad};
			const blf::Output o = ctl.step(m, r);
			T = o.T;
			tau = o.tau;
			const Vec3 ep = Vec3(x[0], x[1], x[2]) - pd;
			const Vec3 ev = Vec3(x[3], x[4], x[5]) - vd;
			const Vec3 Thf = ctl.filterState();
			const Vec3 eT = Vec3(x[6], x[7], x[8]) - Thf;
			accum(M, t, ep, ev, eT, T, tau, o.sat_flags, false);

			for (int i = 0; i < 3; i++) { M.max_xi(i) = fmax(M.max_xi(i), fabs(o.xi_hat(i))); }

			t_end = t;

			if (f && ((n / nc) % c.csv_every == 0)) {
				Vec3 Dv, DU;
				distJournal(t, c.scale, Dv, DU);
				const Dcm R = blf::rotZYX(m.Theta);
				const double un = o.u.norm();
				const Vec3 b3(R(0, 2), R(1, 2), R(2, 2));
				const Vec3 dm = o.u / (-un) - b3;
				const double mis = un > 0 ? dm.norm() : 0.0;
				fprintf(f, "%.5f", t);
				const Vec3 cols[] = {ep, ev, o.xi_hat, eT, m.Theta, o.Theta_d, Thf, Dv, o.Dv_hat, DU, o.DU_hat};

				for (const Vec3 &v : cols) { fprintf(f, ",%.7e,%.7e,%.7e", v(0), v(1), v(2)); }

				fprintf(f, ",%.7e,%.7e,%.7e,%.7e,%.7e,%u\n", T, tau(0), tau(1), tau(2), mis, o.sat_flags);
			}
		}

		double k1[12], k2[12], k3[12], k4[12], xt[12];
		idealRhs(x, t, T, tau, c, k1);

		for (int i = 0; i < 12; i++) { xt[i] = x[i] + 0.5 * c.dt * k1[i]; }

		idealRhs(xt, t + 0.5 * c.dt, T, tau, c, k2);

		for (int i = 0; i < 12; i++) { xt[i] = x[i] + 0.5 * c.dt * k2[i]; }

		idealRhs(xt, t + 0.5 * c.dt, T, tau, c, k3);

		for (int i = 0; i < 12; i++) { xt[i] = x[i] + c.dt * k3[i]; }

		idealRhs(xt, t + c.dt, T, tau, c, k4);

		bool finite = true;

		for (int i = 0; i < 12; i++) {
			x[i] += c.dt / 6.0 * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]);
			finite = finite && std::isfinite(x[i]);
		}

		if (!finite || fabs(x[7]) > 1.5) { M.diverged = true; break; }
	}

	if (f) { fclose(f); }

	printMetrics(M, c, t_end);
	return 0;
}

// ------------------------------------------------------------------------------------------ x500 plant

struct X500 {
	// Gazebo x500 (Tools/simulation/gz/models/x500{,_base}/model.sdf), FRD about the CoM
	double m{2.06431};
	Vec3 J{0.02384, 0.02394, 0.04400};
	double kT{8.54858e-06}, wmax{1000.0}, km{0.016}, tup{0.0125}, tdown{0.025}, cdrag{8.06428e-05};
	// rotor positions (FRD) and reaction-torque sign (ccw rotors 0, 1 -> +z FRD)
	double px[4] {0.174, -0.174, 0.174, -0.174};
	double py[4] {0.174, -0.174, -0.174, 0.174};
	double sz[4] {1.0, 1.0, -1.0, -1.0};
	double Fmax() const { return 4.0 * kT * wmax * wmax; }
};

// PX4 ControlAllocationPseudoInverse + ControlAllocationSequentialDesaturation (MC_AIRMODE 0)
struct Allocator {
	double B[6][4] {};      // effectiveness (normalized rotor thrust -> Mx My Mz Fx Fy Fz)
	double mix[4][6] {};    // normalized pseudo-inverse
	Vec3 tau_max{};         // physical torque per unit normalized torque [N m]
	double F_max{0};        // physical thrust per unit normalized thrust [N]

	void init(const X500 &v)
	{
		const double ct = v.kT * v.wmax * v.wmax;

		for (int i = 0; i < 4; i++) {
			// axis (0, 0, -1): moment = ct (r x a) - ct km a
			B[0][i] = ct * (v.py[i] * -1.0);
			B[1][i] = ct * (-v.px[i] * -1.0);
			B[2][i] = -ct * (v.sz[i] > 0 ? v.km : -v.km) * -1.0;
			B[5][i] = -ct;
		}

		// pinv of the full-rank 4x4 block (rows Mx My Mz Fz)
		matrix::SquareMatrix<double, 4> A;

		for (int i = 0; i < 4; i++) {
			A(0, i) = B[0][i]; A(1, i) = B[1][i]; A(2, i) = B[2][i]; A(3, i) = B[5][i];
		}

		const matrix::SquareMatrix<double, 4> Ai = matrix::inv(A);
		double M[4][6] {};

		for (int i = 0; i < 4; i++) {
			M[i][0] = Ai(i, 0); M[i][1] = Ai(i, 1); M[i][2] = Ai(i, 2); M[i][5] = Ai(i, 3);
		}

		// normalization (ControlAllocationPseudoInverse::updateControlAllocationMatrixScale)
		auto nnz = [&](int col) { int k = 0; for (int i = 0; i < 4; i++) { k += fabs(M[i][col]) > 1e-3; } return k; };
		auto nrm2 = [&](int col) { double s = 0; for (int i = 0; i < 4; i++) { s += M[i][col] * M[i][col]; } return s; };
		double scale[6] {1, 1, 1, 1, 1, 1};
		const double rs = sqrt(nrm2(0) / (nnz(0) / 2.0)), ps = sqrt(nrm2(1) / (nnz(1) / 2.0));
		scale[0] = scale[1] = fmax(rs, ps);
		double ymax = -1e9;

		for (int i = 0; i < 4; i++) { ymax = fmax(ymax, M[i][2]); }

		scale[2] = ymax;

		for (int ax = 2; ax >= 0; ax--) {
			double s = 0; int k = 0;

			for (int i = 0; i < 4; i++) { if (fabs(M[i][3 + ax]) > 1.1920929e-07) { s += fabs(M[i][3 + ax]); k++; } }

			scale[3 + ax] = k ? s / k : scale[5];
		}

		for (int i = 0; i < 4; i++) {
			for (int j = 0; j < 6; j++) {
				mix[i][j] = M[i][j] / scale[j];

				if (fabs(mix[i][j]) < 1e-3) { mix[i][j] = 0; }
			}
		}

		// physical wrench per unit normalized command: W = B mix
		for (int j = 0; j < 3; j++) {
			double s = 0;

			for (int i = 0; i < 4; i++) { s += B[j][i] * mix[i][j]; }

			tau_max(j) = s;
		}

		double s = 0;

		for (int i = 0; i < 4; i++) { s += B[5][i] * mix[i][5]; }

		F_max = s;   // thrust_sp z = -1 -> Fz = -F_max
	}

	static double desatGain(const double *vec, const double *sp, double lo, double hi)
	{
		double kmin = 0, kmax = 0;

		for (int i = 0; i < 4; i++) {
			if (fabs(vec[i]) < 0.2) { continue; }

			if (sp[i] < lo) { const double k = (lo - sp[i]) / vec[i]; kmin = fmin(kmin, k); kmax = fmax(kmax, k); }

			if (sp[i] > hi) { const double k = (hi - sp[i]) / vec[i]; kmin = fmin(kmin, k); kmax = fmax(kmax, k); }
		}

		return kmin + kmax;
	}

	static void desat(double *sp, const double *vec, double lo, double hi, bool increase_only = false)
	{
		double g = desatGain(vec, sp, lo, hi);

		if (increase_only && g < 0) { return; }

		for (int i = 0; i < 4; i++) { sp[i] += g * vec[i]; }

		g = 0.5 * desatGain(vec, sp, lo, hi);

		for (int i = 0; i < 4; i++) { sp[i] += g * vec[i]; }
	}

	// c = (tau_n x, y, z, thrust_n x, y, z) -> rotor commands u in [0, 1]
	void allocate(const double c[6], double u[4]) const
	{
		double thr[4], rol[4], pit[4], yaw[4];

		for (int i = 0; i < 4; i++) {
			u[i] = mix[i][0] * c[0] + mix[i][1] * c[1] + mix[i][3] * c[3] + mix[i][4] * c[4] + mix[i][5] * c[5];
			thr[i] = mix[i][5]; rol[i] = mix[i][0]; pit[i] = mix[i][1]; yaw[i] = mix[i][2];
		}

		desat(u, thr, 0.0, 1.0, true);
		desat(u, rol, 0.0, 1.0);
		desat(u, pit, 0.0, 1.0);

		// mixYaw
		for (int i = 0; i < 4; i++) { u[i] += mix[i][2] * c[2]; }

		desat(u, yaw, 0.0, 1.0 + 0.15);
		desat(u, thr, 0.0, 1.0, true);

		for (int i = 0; i < 4; i++) { u[i] = fmin(fmax(u[i], 0.0), 1.0); }
	}

	void wrench(const double u[4], double &T, Vec3 &tau) const
	{
		T = 0; tau.zero();

		for (int i = 0; i < 4; i++) {
			T -= B[5][i] * u[i];

			for (int j = 0; j < 3; j++) { tau(j) += B[j][i] * u[i]; }
		}
	}
};

struct X500State {
	Vec3 p{}, v{};
	matrix::Quatd q{};   // body FRD -> NED
	Vec3 w{};            // body rates
	double wr[4] {};     // rotor speeds [rad/s]
};

static void x500Deriv(const X500 &V, const X500State &s, const double Tr[4], double tau_yaw, const Vec3 &F_ext,
		      const Vec3 &tau_ext, Vec3 &dv, Vec3 &dw)
{
	const Dcm R(s.q);
	Vec3 Fb(0, 0, 0), Mb(0, 0, 0);
	const Vec3 vb = R.transpose() * s.v;   // air-relative velocity in the body frame (no wind)

	for (int i = 0; i < 4; i++) {
		Fb(2) -= Tr[i];
		Mb(0) += V.py[i] * -Tr[i];
		Mb(1) -= V.px[i] * -Tr[i];
		// rotor drag (gz MulticopterMotorModel): -w |w| c_d v_perp
		Fb(0) -= fabs(s.wr[i]) * V.cdrag * vb(0);
		Fb(1) -= fabs(s.wr[i]) * V.cdrag * vb(1);
	}

	Mb(2) = tau_yaw;   // SITL identification: yaw torque ~ allocated yaw torque through a 3.5 ms lag
	dv = Vec3(0, 0, 9.80665) + (R * Fb + F_ext) / V.m;
	dw = (Mb + tau_ext - s.w.cross(V.J.emult(s.w))).edivide(V.J);
}

static int runX500(Cfg &c)
{
	blf::Params &P = c.P;
	X500 V;
	V.kT = c.kT;
	if (!c.exact_map_set) { P.exact_map = true; }   // the x500 plant is the true rigid body
	if (!c.tilt_meas_yaw_set) { P.tilt_meas_yaw = true; }   // as the PX4 default (BLF_TILT_MEASYAW 1)
	Allocator A;
	A.init(V);
	P.m = V.m;
	P.J = V.J;
	P.g = 9.80665;

	P.T_max = fmin(P.T_max, c.Tmax_frac * A.F_max);

	blf::Controller ctl;

	if (!ctl.setParams(P)) { fprintf(stderr, "invalid parameters\n"); return 2; }

	std::mt19937 rng(c.seed);
	std::normal_distribution<double> nrm(0.0, 1.0);

	const int nc = (int)lround(c.Ts / c.dt);
	const int nsp = (int)lround(c.Tsp / c.Ts);
	const double t0 = -c.t_pre;
	// EKF-like colored position error: critically damped 2nd-order low-pass of white noise at the
	// control rate, scaled to RMS ekf_err (steady state), velocity error = its derivative
	Vec3 ee{}, eed{};
	const double wn_e = 2.0 * kPi * c.ekf_bw;
	const double q_e = c.ekf_err * sqrt(4.0 * wn_e * wn_e * wn_e) * sqrt(c.Ts);   // white-noise increment

	const Vec3 H(0, 0, -2.5);

	X500State s;
	s.p = H;
	const double wh = sqrt(V.m * 9.80665 / (4 * V.kT));

	for (int i = 0; i < 4; i++) { s.wr[i] = wh; }

	ctl.reset(t0, H, Vec3(0, 0, 0), V.m * 9.80665);

	// actuator transport delay: queue of (time, rotor speed commands)
	struct Cmd { double t; double w[4]; };
	std::deque<Cmd> q;
	double wref[4] {wh, wh, wh, wh};
	double tau_yaw_alloc = 0.0, tau_yaw = 0.0;
	double u_prev[4] {0.592, 0.592, 0.592, 0.592};
	double T_app = V.m * 9.80665;
	Vec3 tau_app{};
	bool applied_valid = false;
	Vec3 ypos = H, yvel{};
	std::deque<std::pair<double, std::pair<Vec3, Vec3>>> pos_hist;
	// gyro low-pass (2nd-order Butterworth at gyro_cutoff, as IMU_GYRO_CUTOFF) for state feedback
	Vec3 g1{}, g2{};
	FILE *f = c.csv.empty() ? nullptr : fopen(c.csv.c_str(), "w");

	if (f) {
		fprintf(f, "t,ep1,ep2,ep3,ev1,ev2,ev3,eT1,eT2,eT3,T,tau1,tau2,tau3,Dvh1,Dvh2,Dvh3,p1,p2,p3,"
			"th1,th2,th3,thf1,thf2,thf3,DUh1,DUh2,DUh3,u1,u2,u3,u4,thrn,tqn1,tqn2,tqn3,sat,"
			"Dv1,Dv2,Dv3,DU1,DU2,DU3,vh1,vh2,vh3,Uh1,Uh2,Uh3,U1,U2,U3,Tm,taum1,taum2,taum3\n");
	}

	Metrics M;
	const long N = lround((c.tf - t0) / c.dt);
	double t_end = t0;
	Vec3 F_ext{}, tau_ext{}, Dv_true{}, DU_true{};

	for (long n = 0; n < N; n++) {
		const double t = t0 + n * c.dt;
		const Dcm R(s.q);
		const matrix::Eulerd eul(s.q);
		const Vec3 Th(eul.phi(), eul.theta(), eul.psi());
		const Vec3 Ups = blf::eulerRates(Th, s.w);

		// disturbances of S1 (scaled to the x500: same accelerations)
		F_ext.zero(); tau_ext.zero(); Dv_true.zero(); DU_true.zero();

		if (c.dist && t >= 0.0) {
			Vec3 DvN, DU;
			distPaper(t, DvN, DU);
			Dv_true = DvN / 4.34 * c.scale;
			DU_true = DU * c.scale;

			for (int j = 0; j < 3; j++) {
				if (!(c.dmask & (1 << j))) { Dv_true(j) = 0.0; }

				if (!(c.dmask & (8 << j))) { DU_true(j) = 0.0; }
			}

			F_ext = Dv_true * V.m;
			tau_ext = V.J.emult(DU_true);
		}

		bool new_pos = false;

		if (n % nc == 0) {
			if (c.ekf_err > 0.0) {
				const Vec3 wv(nrm(rng), nrm(rng), nrm(rng));
				const Vec3 acc_e = ee * (-wn_e * wn_e) - eed * (2.0 * wn_e);
				eed += acc_e * c.Ts + wv * q_e;
				ee += eed * c.Ts;
			}

			pos_hist.push_back({t, {s.p + ee, s.v + eed}});

			while (pos_hist.size() > 2 && pos_hist[1].first <= t - c.pos_delay + 1e-9) { pos_hist.pop_front(); }
		}

		if (n % (nc * nsp) == 0) {
			const auto &ph = pos_hist.front().second;
			ypos = ph.first + Vec3(nrm(rng), nrm(rng), nrm(rng)) * c.pos_noise;
			yvel = ph.second;
			new_pos = true;
		}

		if (n % nc == 0) {
			// gyro filter at the control rate
			{
				const double fs = 1.0 / c.Ts, fr = fs / c.gyro_cutoff;
				const double ohm = tan(kPi / fr), cc = 1.0 + 2.0 * cos(kPi / 4.0) * ohm + ohm * ohm;
				const double b0 = ohm * ohm / cc, b1 = 2 * b0, b2 = b0;
				const double a1 = 2.0 * (ohm * ohm - 1.0) / cc, a2 = (1.0 - 2.0 * cos(kPi / 4.0) * ohm + ohm * ohm) / cc;
				// direct form II
				const Vec3 x0 = s.w - g1 * a1 - g2 * a2;
				const Vec3 y = x0 * b0 + g1 * b1 + g2 * b2;
				g2 = g1; g1 = x0;
				(void)y;
				blf::Measurements m;
				m.t = t;
				m.Theta = Th + Vec3(nrm(rng), nrm(rng), nrm(rng)) * c.att_noise;
				m.new_position = new_pos;
				m.t_position = t;
				m.p = ypos;
				m.v = yvel;
				m.Upsilon = blf::eulerRates(Th, y);
				m.applied_valid = c.ca_fb && applied_valid;
				m.T_applied = T_app;
				m.tau_applied = tau_app;

				Vec3 pd = H, vd{}, ad{};

				if (t >= 0.0) {
					refS1(t, pd, vd, ad);
					pd += H;
				}

				blf::Reference r{pd, vd, ad};
				const blf::Output o = ctl.step(m, r);

				// normalized setpoints -> allocator -> rotor speed commands
				const double thrn = fmin(fmax(o.T / A.F_max, 0.0), 1.0);
				double cc6[6] {0, 0, 0, 0, 0, -thrn};
				uint32_t flags = o.sat_flags;

				if (o.T / A.F_max > 1.0) { flags |= blf::SAT_THRUST_NORM; }

				for (int j = 0; j < 3; j++) {
					const double tn = o.tau(j) / A.tau_max(j);
					cc6[j] = fmin(fmax(tn, -1.0), 1.0);

					if (fabs(tn) > 1.0) { flags |= (blf::SAT_TORQUE_R << j); }
				}

				double u[4];
				A.allocate(cc6, u);
				double Ta; Vec3 ta;
				A.wrench(u, Ta, ta);
				const bool alloc_sat = fabs(Ta - o.T) > 0.01 * A.F_max || (ta - o.tau).norm() > 0.01 * A.tau_max(2);
				T_app = Ta;
				tau_app = ta;
				tau_yaw_alloc = ta(2);
				applied_valid = true;
				Cmd cmd{t + c.delay, {}};

				for (int i = 0; i < 4; i++) { cmd.w[i] = V.wmax * sqrt(fmax(u[i], 0.0)); u_prev[i] = u[i]; }

				q.push_back(cmd);

				const Vec3 ep = s.p - pd;
				const Vec3 ev = s.v - vd;
				Vec3 eT = Th - ctl.filterState();
				eT(2) = blf::wrapPi(eT(2));

				if (t >= 0.0) {
					accum(M, t, ep, ev, eT, o.T, o.tau, flags, alloc_sat);

					for (int i = 0; i < 3; i++) {
						M.max_xi(i) = fmax(M.max_xi(i), fabs(o.xi_hat(i)));
						M.max_alpha(i) = fmax(M.max_alpha(i), fabs(o.alpha(i)));
					}

					t_end = t;

					if (!std::isfinite(o.T) || ep.norm() > 5.0 || s.p(2) > 0.0) { M.diverged = true; M.t_fail = t; break; }
				}

				if (f && ((n / nc) % c.csv_every == 0)) {
					fprintf(f, "%.4f", t);
					auto w3 = [&](const Vec3 & x) { fprintf(f, ",%.6e,%.6e,%.6e", x(0), x(1), x(2)); };
					w3(ep); w3(ev); w3(eT);
					fprintf(f, ",%.6e", o.T); w3(o.tau); w3(o.Dv_hat); w3(s.p); w3(Th); w3(ctl.filterState()); w3(o.DU_hat);
					fprintf(f, ",%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%u", u[0], u[1], u[2], u[3], thrn, cc6[0], cc6[1], cc6[2],
						flags | (alloc_sat ? blf::SAT_ALLOC_TAU : 0u));
					w3(Dv_true); w3(DU_true); w3(o.v_hat); w3(o.Upsilon_hat); w3(Ups);
					fprintf(f, ",%.6e", o.T_model); w3(o.tau_model);
					fprintf(f, "\n");
				}
			}
		}

		// delayed commands reach the motors
		while (!q.empty() && q.front().t <= t + 1e-12) {
			for (int i = 0; i < 4; i++) { wref[i] = q.front().w[i]; }

			q.pop_front();
		}

		// rotor speed dynamics (gz FirstOrderFilter, up/down time constants), exact per step
		double Tr[4];

		for (int i = 0; i < 4; i++) {
			const double tc = wref[i] > s.wr[i] ? V.tup : V.tdown;
			const double a = exp(-c.dt / tc);
			s.wr[i] = a * s.wr[i] + (1 - a) * wref[i];
			Tr[i] = V.kT * s.wr[i] * s.wr[i];
		}

		{
			const double ay = c.yaw_tc > 0 ? exp(-c.dt / c.yaw_tc) : 0.0;
			tau_yaw = ay * tau_yaw + (1 - ay) * tau_yaw_alloc;
		}

		// rigid body: RK4 on (p, v, q, w) with constant rotor thrust over the step
		auto deriv = [&](const X500State & st, Vec3 & dp, Vec3 & dv, matrix::Quatd & dq, Vec3 & dw) {
			x500Deriv(V, st, Tr, tau_yaw, F_ext, tau_ext, dv, dw);
			dp = st.v;
			dq = st.q.derivative1(st.w);
		};
		auto add = [&](const X500State & st, double h, const Vec3 & dp, const Vec3 & dv, const matrix::Quatd & dq,
		const Vec3 & dw) {
			X500State o = st;
			o.p = st.p + dp * h;
			o.v = st.v + dv * h;
			o.q = st.q + dq * h;
			o.w = st.w + dw * h;
			return o;
		};
		Vec3 p1, v1, w1, p2, v2, w2, p3, v3_, w3, p4, v4, w4;
		matrix::Quatd q1, q2, q3, q4;
		deriv(s, p1, v1, q1, w1);
		const X500State s2 = add(s, 0.5 * c.dt, p1, v1, q1, w1);
		deriv(s2, p2, v2, q2, w2);
		const X500State s3 = add(s, 0.5 * c.dt, p2, v2, q2, w2);
		deriv(s3, p3, v3_, q3, w3);
		const X500State s4 = add(s, c.dt, p3, v3_, q3, w3);
		deriv(s4, p4, v4, q4, w4);
		s.p += (p1 + p2 * 2.0 + p3 * 2.0 + p4) * (c.dt / 6.0);
		s.v += (v1 + v2 * 2.0 + v3_ * 2.0 + v4) * (c.dt / 6.0);
		s.q = s.q + (q1 + q2 * 2.0 + q3 * 2.0 + q4) * (c.dt / 6.0);
		s.q.normalize();
		s.w += (w1 + w2 * 2.0 + w3 * 2.0 + w4) * (c.dt / 6.0);

		if (!std::isfinite(s.p(0)) || !std::isfinite(s.w(0))) { M.diverged = true; M.t_fail = t; break; }
	}

	(void)u_prev;

	if (f) { fclose(f); }

	printMetrics(M, c, t_end);
	return 0;
}

int main(int argc, char **argv)
{
	Cfg c;
	parseArgs(argc, argv, c);

	if (c.plant == "paper") { return runPaper(c); }

	if (c.plant == "x500") { return runX500(c); }

	if (c.plant == "ideal") { return runIdeal(c); }

	fprintf(stderr, "unknown plant\n");
	return 2;
}
