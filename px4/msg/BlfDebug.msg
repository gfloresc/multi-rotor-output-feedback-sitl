# blf_control: signals of the BLF + EHGO output-feedback controller, one sample per control step
# (logged at full rate; scripts/postprocess.py). Units: SI, NED / FRD, ZYX Euler angles.

uint64 timestamp              # time since system start (microseconds)
uint64 timestamp_sample       # vehicle_attitude sample of this step

uint8 STATE_IDLE = 0
uint8 STATE_TAKEOFF = 1
uint8 STATE_HOVER = 2
uint8 STATE_LAND = 3
uint8 STATE_TOUCHDOWN = 4
uint8 state

uint8 FLAG_COMP = 1           # disturbance compensation (BLF_COMP)
uint8 FLAG_OF = 2             # output feedback (BLF_OF)
uint8 FLAG_SCENARIO = 4       # scenario clock running
uint8 FLAG_NEW_POS = 8        # new position sample (position EHGO updated)
uint8 FLAG_HOLD_D = 16        # disturbance estimates held at zero (ground contact)
uint8 FLAG_APPLIED = 32       # observers use the allocated thrust/torque (actuator_motors, BLF_OBS_ALLOC)
uint8 flags

float32 t_scen                # scenario time [s] (-1: not running)
float32 dt                    # control period [s]
float32 dt_pos                # T of the position EHGO update in this step [s] (0: none)

float32[3] p                  # position used by the law [m]
float32[3] p_meas             # latest position sample (EKF) [m]
float32[3] v                  # EKF velocity [m/s]
float32[3] p_d                # reference [m]
float32[3] v_d
float32[3] a_d
float32[3] e_p                # p - p_d
float32[3] e_v                # v (EKF) - v_d
float32[3] e_v_hat            # velocity used by the law - v_d
float32[3] alpha
float32[3] alpha_dot          # [m/s^2]
float32[3] xi_hat
float32[3] u                  # [m/s^2]
float32 thrust                # T [N]
float32[3] tau                # [N m]

float32[3] theta              # measured Theta (psi unwrapped) [rad]
float32[3] theta_d            # Theta_d from the allocation (raw) [rad]
float32[3] theta_f            # command filter output [rad]
float32[3] dtheta_f
float32[3] ddtheta_f
float32[3] e_theta            # Theta - Theta_f [rad]
float32[3] beta
float32[3] zeta_hat
float32[3] upsilon            # Euler-angle rates from the gyro [rad/s]

float32[3] p_hat              # position EHGO (at its last update)
float32[3] v_hat
float32[3] dv_hat             # [m/s^2]
float32[3] theta_hat          # attitude EHGO
float32[3] upsilon_hat
float32[3] du_hat             # [rad/s^2]

float32 thrust_model          # thrust seen by the observers (motor model) [N]
float32[3] tau_model          # [N m]
float32 thrust_applied        # thrust/torque produced by the allocator output (previous step) [N]
float32[3] tau_applied        # [N m]
float32 thrust_norm           # normalized setpoints sent to the control allocator
float32[3] torque_norm

float32[3] dv_true            # injected disturbance, as acceleration [m/s^2] (inertial)
float32[3] du_true            # injected disturbance, as angular acceleration [rad/s^2] (body)

uint32 sat_flags              # blf::SatFlag bits (BlfCore.hpp)
