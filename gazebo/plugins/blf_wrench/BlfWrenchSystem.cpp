/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *	notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *	notice, this list of conditions and the following disclaimer in
 *	the documentation and/or other materials provided with the
 *	distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *	used to endorse or promote products derived from this software
 *	without specific prior written permission.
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


#include "BlfWrenchSystem.hpp"

#include <cmath>

#include <gz/msgs/float_v.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/World.hh>
#include <gz/sim/components/Inertial.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/LinearVelocity.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/Wind.hh>

using namespace custom;

GZ_ADD_PLUGIN(
	BlfWrenchSystem,
	gz::sim::System,
	gz::sim::ISystemConfigure,
	gz::sim::ISystemPreUpdate
)

void BlfWrenchSystem::Configure(const gz::sim::Entity &entity,
				const std::shared_ptr<const sdf::Element> &sdf,
				gz::sim::EntityComponentManager &ecm,
				gz::sim::EventManager &)
{
	if (sdf->HasElement("link_name")) {
		_link_name = sdf->Get<std::string>("link_name");
	}

	if (sdf->HasElement("air_density")) {
		_rho = sdf->Get<double>("air_density");
	}

	if (sdf->HasElement("body_cda")) {
		_cda = sdf->Get<gz::math::Vector3d>("body_cda");
	}

	if (sdf->HasElement("rotor_drag_coefficient")) {
		_rotor_drag_coef = sdf->Get<double>("rotor_drag_coefficient");
	}

	if (sdf->HasElement("rotor_velocity_slowdown")) {
		_rotor_slowdown = sdf->Get<double>("rotor_velocity_slowdown");
	}

	if (sdf->HasElement("rotor_count")) {
		_rotor_count = sdf->Get<int>("rotor_count");
	}

	if (sdf->HasElement("report_every")) {
		_report_every = std::max(1, sdf->Get<int>("report_every"));
	}

	const auto world_name = gz::sim::World(entity).Name(ecm).value_or("default");
	const std::string topic = "/world/" + world_name + "/blf_wrench";

	if (!_node.Subscribe(topic, &BlfWrenchSystem::onWrench, this)) {
		gzerr << "[BlfWrenchSystem] failed to subscribe to " << topic << std::endl;

	} else {
		gzmsg << "[BlfWrenchSystem] listening on " << topic << std::endl;
	}

	const std::string wind_topic = "/world/" + world_name + "/blf_wind";

	if (!_node.Subscribe(wind_topic, &BlfWrenchSystem::onWind, this)) {
		gzerr << "[BlfWrenchSystem] failed to subscribe to " << wind_topic << std::endl;
	}

	_aero_pub = _node.Advertise<gz::msgs::Float_V>("/world/" + world_name + "/blf_aero");

	// wind entity read by the MulticopterMotorModel (rotor drag with the velocity relative to the air)
	_wind_entity = ecm.EntityByComponents(gz::sim::components::Wind());

	if (_wind_entity == gz::sim::kNullEntity) {
		_wind_entity = ecm.CreateEntity();
		ecm.CreateComponent(_wind_entity, gz::sim::components::Wind());
		ecm.CreateComponent(_wind_entity, gz::sim::components::WorldLinearVelocity(gz::math::Vector3d::Zero));
	}

	gzmsg << "[BlfWrenchSystem] wind: body CdA " << _cda << " m^2, air density " << _rho << " kg/m^3, rotor drag "
	      << _rotor_drag_coef << std::endl;
}

void BlfWrenchSystem::onWrench(const gz::msgs::EntityWrench &msg)
{
	std::lock_guard<std::mutex> lock(_mutex);
	_model_name = msg.entity().name();
	_force_world.Set(msg.wrench().force().x(), msg.wrench().force().y(), msg.wrench().force().z());
	_torque_body.Set(msg.wrench().torque().x(), msg.wrench().torque().y(), msg.wrench().torque().z());
	_new_msg = true;
}

void BlfWrenchSystem::onWind(const gz::msgs::Vector3d &msg)
{
	std::lock_guard<std::mutex> lock(_mutex);
	_wind_world.Set(msg.x(), msg.y(), msg.z());
	_new_wind = true;
}

bool BlfWrenchSystem::resolveVehicle(gz::sim::EntityComponentManager &ecm)
{
	if (_link != gz::sim::kNullEntity && _link_model_name == _model_name) {
		return true;
	}

	if (_model_name.empty()) {
		return false;
	}

	const gz::sim::Entity model_entity = ecm.EntityByComponents(gz::sim::components::Name(_model_name),
					     gz::sim::components::Model());

	if (model_entity == gz::sim::kNullEntity) {
		return false;
	}

	gz::sim::Model model(model_entity);
	_link = model.LinkByName(ecm, _link_name);
	_link_model_name = _model_name;

	if (_link == gz::sim::kNullEntity) {
		gzerr << "[BlfWrenchSystem] link " << _link_name << " not found in " << _model_name << std::endl;
		return false;
	}

	gz::sim::Link(_link).EnableVelocityChecks(ecm, true); // creates the WorldPose/WorldLinearVelocity components

	// rotors of the report (rotor_i link, rotor_i_joint)
	_rotor_links.clear();
	_rotor_joints.clear();

	for (int i = 0; i < _rotor_count; i++) {
		const gz::sim::Entity l = model.LinkByName(ecm, "rotor_" + std::to_string(i));
		const gz::sim::Entity j = model.JointByName(ecm, "rotor_" + std::to_string(i) + "_joint");

		if (l != gz::sim::kNullEntity && j != gz::sim::kNullEntity) {
			gz::sim::Link(l).EnableVelocityChecks(ecm, true);
			_rotor_links.push_back(l);
			_rotor_joints.push_back(j);
		}
	}

	gzmsg << "[BlfWrenchSystem] vehicle " << _model_name << "::" << _link_name << ", " << _rotor_links.size()
	      << " rotors for the aerodynamic report" << std::endl;
	return true;
}

void BlfWrenchSystem::PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm)
{
	if (info.paused) {
		return;
	}

	std::lock_guard<std::mutex> lock(_mutex);

	// wind model active while wind messages arrive (blf_control BLF_WIND_EN = 1)
	if (_new_wind) {
		_new_wind = false;
		_have_wind = true;
		_last_wind_sim_time = info.simTime;
	}

	const bool wind_active = _have_wind && info.simTime - _last_wind_sim_time <= std::chrono::milliseconds(100);
	const gz::math::Vector3d wind = wind_active ? _wind_world : gz::math::Vector3d::Zero;

	// wind of the gz wind entity (read by the MulticopterMotorModel in this step)
	if (_wind_entity != gz::sim::kNullEntity) {
		ecm.SetComponentData<gz::sim::components::WorldLinearVelocity>(_wind_entity, wind);
	}

	if (_new_msg) {
		_new_msg = false;
		_have_msg = true;
		_last_msg_sim_time = info.simTime;
	}

	if (!resolveVehicle(ecm)) {
		return;
	}

	gz::sim::Link link(_link);
	const auto pose = link.WorldPose(ecm);
	const auto vel = link.WorldLinearVelocity(ecm);
	const auto inertial = ecm.Component<gz::sim::components::Inertial>(_link);

	if (!pose || !vel || !inertial) {
		return;
	}

	const gz::math::Quaterniond &q = pose->Rot();

	// body drag: quadratic in the velocity relative to the air, along the body axes, applied at the CoM (wind model
	// active only)
	const gz::math::Vector3d v_air = *vel - wind;
	const gz::math::Vector3d v_b = q.RotateVectorReverse(v_air);
	const gz::math::Vector3d f_b(-0.5 * _rho * _cda.X() * std::abs(v_b.X()) * v_b.X(),
				     -0.5 * _rho * _cda.Y() * std::abs(v_b.Y()) * v_b.Y(),
				     -0.5 * _rho * _cda.Z() * std::abs(v_b.Z()) * v_b.Z());
	const gz::math::Vector3d f_body = wind_active ? q.RotateVector(f_b) : gz::math::Vector3d::Zero;

	gz::math::Vector3d force = f_body;
	gz::math::Vector3d torque_world{};

	// disturbance wrench of S1 (while blf_control publishes it)
	if (_have_msg && info.simTime - _last_msg_sim_time <= std::chrono::milliseconds(100)) {
		force += _force_world;
		torque_world = q.RotateVector(_torque_body);
	}

	const gz::math::Vector3d com_offset = inertial->Data().Pose().Pos();
	link.AddWorldWrench(ecm, force, torque_world, com_offset);

	// report: body drag and the rotor drag of the motor model, -|w| c_rd v_air,perp per rotor (axis: body z)
	if (wind_active && ++_steps % _report_every == 0) {
		gz::math::Vector3d f_rotor{};
		const gz::math::Vector3d axis = q.RotateVector(gz::math::Vector3d::UnitZ);

		for (size_t i = 0; i < _rotor_links.size(); i++) {
			const auto v_rotor = gz::sim::Link(_rotor_links[i]).WorldLinearVelocity(ecm);
			const auto jv = ecm.Component<gz::sim::components::JointVelocity>(_rotor_joints[i]);

			if (!v_rotor || !jv || jv->Data().empty()) {
				continue;
			}

			const double w_real = jv->Data()[0] * _rotor_slowdown;
			const gz::math::Vector3d va = *v_rotor - wind;
			const gz::math::Vector3d v_perp = va - va.Dot(axis) * axis;
			f_rotor += -std::abs(w_real) * _rotor_drag_coef * v_perp;
		}

		gz::msgs::Float_V msg;
		const gz::math::Vector3d total = f_body + f_rotor;

		for (const gz::math::Vector3d &v : {total, f_body, f_rotor, wind, v_air}) {
			msg.add_data(static_cast<float>(v.X()));
			msg.add_data(static_cast<float>(v.Y()));
			msg.add_data(static_cast<float>(v.Z()));
		}

		_aero_pub.Publish(msg);
	}
}
