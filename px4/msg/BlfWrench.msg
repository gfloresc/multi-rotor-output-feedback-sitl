# External wrench requested by blf_control for disturbance injection in simulation.
# Forwarded by gz_bridge to the BlfWrenchSystem Gazebo plugin (applied at the CoM).

uint64 timestamp          # time since system start (microseconds)
float32[3] force_ned      # force in the inertial NED frame [N]
float32[3] torque_frd     # torque in the body FRD frame [N m]
float32[3] wind_ned       # wind (air velocity w.r.t. the ground), inertial NED frame [m/s]: the BlfWrenchSystem plugin
                          # sets the gz wind entity (rotor drag of the MulticopterMotorModel) and applies the body drag
bool wind_enabled         # wind model active (BLF_WIND_EN): gz_bridge forwards wind_ned, the plugin applies the body drag
