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
 * @file BlfWrenchSystem.hpp
 *
 * Gazebo world system for the blf_control experiments:
 *  - S1: applies the disturbance wrench requested by blf_control (uORB blf_wrench, forwarded by gz_bridge on
 *    /world/<world>/blf_wrench) at the CoM of the vehicle link;
 *  - S3: wind. Maintains the gz wind entity (components::Wind + WorldLinearVelocity) with the wind velocity
 *    received on /world/<world>/blf_wind, so that the MulticopterMotorModel computes the rotor drag with the
 *    velocity relative to the air, and applies the quadratic body drag (fuselage, arms, legs) computed with the
 *    velocity of the vehicle link relative to the air. The total aerodynamic force (body drag + rotor drag with the
 *    formula of the motor model) is published on /world/<world>/blf_aero for the log. The wind model (wind entity
 *    velocity and body drag) is active only while wind messages arrive (blf_control BLF_WIND_EN = 1); otherwise
 *    the wind is zero and no body drag is applied (S1/S2 unchanged).
 *
 * SDF parameters: link_name (base_link), air_density [kg/m^3] (1.225), body_cda [m^2] (Cd*A along the body x, y, z
 * axes; 0.04 0.04 0.045), rotor_drag_coefficient (as the motor model, 8.06428e-05), rotor_velocity_slowdown (10),
 * rotor_count (4), report_every [steps] (4).
 */

#pragma once

#include <mutex>
#include <string>
#include <vector>

#include <gz/math/Vector3.hh>
#include <gz/msgs/entity_wrench.pb.h>
#include <gz/msgs/vector3d.pb.h>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>

namespace custom
{
class BlfWrenchSystem:
	public gz::sim::System,
	public gz::sim::ISystemConfigure,
	public gz::sim::ISystemPreUpdate
{
public:
	void Configure(const gz::sim::Entity &entity,
		       const std::shared_ptr<const sdf::Element> &sdf,
		       gz::sim::EntityComponentManager &ecm,
		       gz::sim::EventManager &eventMgr) final;

	void PreUpdate(const gz::sim::UpdateInfo &info,
		       gz::sim::EntityComponentManager &ecm) final;

private:
	void onWrench(const gz::msgs::EntityWrench &msg);
	void onWind(const gz::msgs::Vector3d &msg);
	bool resolveVehicle(gz::sim::EntityComponentManager &ecm);

	gz::transport::Node _node;
	gz::transport::Node::Publisher _aero_pub;
	std::mutex _mutex;

	// disturbance wrench (S1)
	std::string _link_name{"base_link"};
	std::string _model_name;
	gz::math::Vector3d _force_world{};
	gz::math::Vector3d _torque_body{};
	bool _new_msg{false};
	bool _have_msg{false};
	std::chrono::steady_clock::duration _last_msg_sim_time{};
	gz::sim::Entity _link{gz::sim::kNullEntity};
	std::string _link_model_name;

	// wind (S3)
	gz::math::Vector3d _wind_world{};                ///< wind velocity, world ENU [m/s]
	bool _new_wind{false};
	bool _have_wind{false};
	std::chrono::steady_clock::duration _last_wind_sim_time{};
	gz::sim::Entity _wind_entity{gz::sim::kNullEntity};
	double _rho{1.225};
	gz::math::Vector3d _cda{0.04, 0.04, 0.045};      ///< Cd*A along the body axes [m^2]
	double _rotor_drag_coef{8.06428e-05};
	double _rotor_slowdown{10.0};
	int _rotor_count{4};
	int _report_every{4};
	uint64_t _steps{0};
	std::vector<gz::sim::Entity> _rotor_links;
	std::vector<gz::sim::Entity> _rotor_joints;
};
} // end namespace custom
