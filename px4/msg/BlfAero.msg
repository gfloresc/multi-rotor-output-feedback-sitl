# Aerodynamic force on the vehicle in wind (scenario S3), reported by the BlfWrenchSystem Gazebo plugin through
# gz_bridge. Body drag (fuselage, arms, legs; applied by the plugin at the CoM) and rotor drag (applied by the gz
# MulticopterMotorModel with the same wind; computed by the plugin with its formula for this report).
# Inertial NED frame.

uint64 timestamp           # time since system start (microseconds)
float32[3] force_ned       # total aerodynamic force: body drag + rotor drag [N]
float32[3] force_body_ned  # body quadratic drag -1/2 rho CdA |v_air| v_air (body axes) [N]
float32[3] force_rotor_ned # rotor drag of the rotors -|w_i| c_rd v_air,perp,i [N]
float32[3] wind_ned        # wind velocity [m/s]
float32[3] v_air_ned       # velocity of the vehicle relative to the air (v - wind) [m/s]
