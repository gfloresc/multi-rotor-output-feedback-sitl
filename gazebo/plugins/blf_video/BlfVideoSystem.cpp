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


/**
 * @file BlfVideoSystem.cpp
 *
 * Gazebo world system for the comparison videos of blf_control (scripts/record_videos.sh):
 *  - follow camera: the static camera model is moved to the vehicle position (low-passed, time constant
 *    follow_tc) plus camera_offset, looking at it;
 *  - reference marker: sphere at the current reference position, drawn at vehicle position - e_p (e_p from the
 *    /world/<world>/blf_viz messages of gz_bridge: [t_scen, BLF_SCEN, e_p ENU]), so that no frame origin is needed;
 *  - reference path: when an S1 helix scenario (BLF_SCEN 1) starts, the path_count spheres path_prefix<i> are placed on
 *    the whole helix p_d(t) - p_d(0) = (0.4 sin(pi t), 0.4 t, 0.6 (cos(pi t) - 1)) ENU, t in [0, path_T] (helix scenario S1 of the paper);
 *  - vehicle trail: the trail_count spheres trail_prefix<i> hold the last trail_count positions of the vehicle, one every
 *    trail_period (ring buffer: one sphere moves per period); with trail_reset_on_start the trail is cleared when a
 *    scenario starts (t_scen crosses 0).
 * Hidden models are parked 20 m below the ground.
 */

#include <cmath>
#include <mutex>
#include <string>
#include <vector>

#include <gz/math/Pose3.hh>
#include <gz/msgs/float_v.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/World.hh>
#include <gz/transport/Node.hh>

namespace custom
{
class BlfVideoSystem:
	public gz::sim::System,
	public gz::sim::ISystemConfigure,
	public gz::sim::ISystemPreUpdate
{
public:
	void Configure(const gz::sim::Entity &entity, const std::shared_ptr<const sdf::Element> &sdf,
		       gz::sim::EntityComponentManager &ecm, gz::sim::EventManager &) final
	{
		_model_prefix = sdf->Get<std::string>("model_prefix", _model_prefix).first;
		_link_name = sdf->Get<std::string>("link_name", _link_name).first;
		_camera_model = sdf->Get<std::string>("camera_model", _camera_model).first;
		_camera_offset = sdf->Get<gz::math::Vector3d>("camera_offset", _camera_offset).first;
		_follow_tc = sdf->Get<double>("follow_tc", _follow_tc).first;
		_reference_model = sdf->Get<std::string>("reference_model", _reference_model).first;
		_path_prefix = sdf->Get<std::string>("path_prefix", "").first;
		_path_count = sdf->Get<int>("path_count", 0).first;
		_path_T = sdf->Get<double>("path_T", 6.0).first;
		_trail_prefix = sdf->Get<std::string>("trail_prefix", "").first;
		_trail_count = sdf->Get<int>("trail_count", 0).first;
		_trail_period = sdf->Get<double>("trail_period", 0.05).first;
		_trail_reset = sdf->Get<bool>("trail_reset_on_start", false).first;

		const gz::math::Vector3d d = -_camera_offset;
		_camera_rot = gz::math::Quaterniond(0.0, std::atan2(-d.Z(), std::hypot(d.X(), d.Y())), std::atan2(d.Y(), d.X()));

		const auto name = ecm.Component<gz::sim::components::Name>(entity);
		const std::string world = name ? name->Data() : "blf_world";
		_node.Subscribe("/world/" + world + "/blf_viz", &BlfVideoSystem::onViz, this);
	}

	void PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm) final
	{
		if (_link == gz::sim::kNullEntity) {
			resolve(ecm);
			return;
		}

		const auto pose = gz::sim::Link(_link).WorldPose(ecm);

		if (!pose) {
			return;
		}

		const gz::math::Vector3d p = pose->Pos();
		const double t = std::chrono::duration<double>(info.simTime).count();
		const double dt = (_t_last < 0.0) ? 0.0 : t - _t_last;
		_t_last = t;

		// follow camera
		if (_camera != gz::sim::kNullEntity) {
			if (!_cam_init) {
				_p_cam = p;
				_cam_init = true;

			} else if (dt > 0.0) {
				_p_cam += (p - _p_cam) * std::min(1.0, dt / std::max(_follow_tc, 1e-3));
			}

			setPose(ecm, _camera, gz::math::Pose3d(_p_cam + _camera_offset, _camera_rot));
		}

		float t_scen = -1.f, scen = 0.f;
		gz::math::Vector3d e_p;
		bool fresh = false;
		{
			std::lock_guard<std::mutex> lock(_mutex);
			fresh = _new_viz;
			_new_viz = false;
			t_scen = _t_scen;
			scen = _scen;
			e_p = _e_p;
		}

		if (fresh && _reference != gz::sim::kNullEntity) {
			const gz::math::Vector3d pd = p - e_p;
			setPose(ecm, _reference, gz::math::Pose3d(pd, gz::math::Quaterniond::Identity));

			// optionally, the trail restarts with the scenario (no takeoff/settling in it)
			if (t_scen >= 0.f && _prev_t_scen < 0.f && _trail_reset) {
				for (const auto &e : _trail) {
					setPose(ecm, e, gz::math::Pose3d(gz::math::Vector3d(0, 0, -20), gz::math::Quaterniond::Identity));
				}

				_trail_next = 0;
			}

			// whole helix at the start of an S1 scenario
			if (t_scen >= 0.f && _prev_t_scen < 0.f) {
				for (size_t i = 0; i < _path.size(); i++) {
					const double s = _path_T * i / std::max<size_t>(1, _path.size() - 1);
					const gz::math::Vector3d q = (static_cast<int>(scen) == 1)
								     ? pd + gz::math::Vector3d(0.4 * std::sin(M_PI * s), 0.4 * s, 0.6 * (std::cos(M_PI * s) - 1.0))
								     : gz::math::Vector3d(0, 0, -20);
					setPose(ecm, _path[i], gz::math::Pose3d(q, gz::math::Quaterniond::Identity));
				}
			}

			_prev_t_scen = t_scen;
		}

		// vehicle trail
		// (ring: every trail_period the oldest sphere moves to the current position)
		if (!_trail.empty() && t - _last_trail >= _trail_period) {
			_last_trail = t;
			setPose(ecm, _trail[_trail_next], gz::math::Pose3d(p, gz::math::Quaterniond::Identity));
			_trail_next = (_trail_next + 1) % _trail.size();
		}
	}

private:
	void onViz(const gz::msgs::Float_V &msg)
	{
		if (msg.data_size() < 5) {
			return;
		}

		std::lock_guard<std::mutex> lock(_mutex);
		_t_scen = msg.data(0);
		_scen = msg.data(1);
		_e_p = gz::math::Vector3d(msg.data(2), msg.data(3), msg.data(4));
		_new_viz = true;
	}

	void resolve(gz::sim::EntityComponentManager &ecm)
	{
		// the vehicle: first model whose name starts with model_prefix
		ecm.Each<gz::sim::components::Model, gz::sim::components::Name>(
			[&](const gz::sim::Entity & e, const gz::sim::components::Model *, const gz::sim::components::Name * n) -> bool {
				if (n->Data().rfind(_model_prefix, 0) == 0)
				{
					const auto link = gz::sim::Model(e).LinkByName(ecm, _link_name);

					if (link != gz::sim::kNullEntity) {
						_link = link;
						return false;
					}
				}

				return true;
			});

		if (_link == gz::sim::kNullEntity) {
			return;
		}

		_camera = find(ecm, _camera_model);
		_reference = find(ecm, _reference_model);

		for (int i = 0; i < _path_count; i++) {
			_path.push_back(find(ecm, _path_prefix + std::to_string(i)));
		}

		for (int i = 0; i < _trail_count; i++) {
			_trail.push_back(find(ecm, _trail_prefix + std::to_string(i)));
		}
	}

	static gz::sim::Entity find(gz::sim::EntityComponentManager &ecm, const std::string &name)
	{
		if (name.empty()) {
			return gz::sim::kNullEntity;
		}

		return ecm.EntityByComponents(gz::sim::components::Name(name), gz::sim::components::Model());
	}

	static void setPose(gz::sim::EntityComponentManager &ecm, gz::sim::Entity e, const gz::math::Pose3d &pose)
	{
		// static models: update the Pose component (read by the rendering and sensors systems)
		if (e == gz::sim::kNullEntity) {
			return;
		}

		auto comp = ecm.Component<gz::sim::components::Pose>(e);

		if (comp) {
			*comp = gz::sim::components::Pose(pose);
			ecm.SetChanged(e, gz::sim::components::Pose::typeId, gz::sim::ComponentState::OneTimeChange);
		}
	}

	gz::transport::Node _node;
	std::mutex _mutex;
	std::string _model_prefix{"x500"};
	std::string _link_name{"base_link"};
	std::string _camera_model{"blf_cam"};
	gz::math::Vector3d _camera_offset{2.5, -3.5, 1.5};
	gz::math::Quaterniond _camera_rot;
	double _follow_tc{0.5};
	std::string _reference_model{"blf_ref"};
	std::string _path_prefix, _trail_prefix;
	int _path_count{0}, _trail_count{0};
	double _path_T{6.0}, _trail_period{0.05};
	gz::sim::Entity _link{gz::sim::kNullEntity}, _camera{gz::sim::kNullEntity}, _reference{gz::sim::kNullEntity};
	std::vector<gz::sim::Entity> _path, _trail;
	size_t _trail_next{0};
	bool _trail_reset{false};
	gz::math::Vector3d _p_cam, _e_p;
	bool _cam_init{false}, _new_viz{false};
	float _t_scen{-1.f}, _scen{0.f}, _prev_t_scen{-1.f};
	double _t_last{-1.0}, _last_trail{-1e9};
};
} // namespace custom

GZ_ADD_PLUGIN(custom::BlfVideoSystem, gz::sim::System, custom::BlfVideoSystem::ISystemConfigure,
	      custom::BlfVideoSystem::ISystemPreUpdate)
