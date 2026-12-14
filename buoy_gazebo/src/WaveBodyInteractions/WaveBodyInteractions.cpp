// Copyright 2022 Open Source Robotics Foundation, Inc. and Monterey Bay Aquarium Research Institute
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "WaveBodyInteractions.hpp"

#include <cmath>
#include <cstdio>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/common/Profiler.hh>
#include <gz/common/URI.hh>
#include <gz/math/Vector3.hh>
#include <gz/msgs.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Types.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/AngularAcceleration.hh>
#include <gz/sim/components/Gravity.hh>
#include <gz/sim/components/JointForceCmd.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/JointVelocityCmd.hh>
#include <gz/sim/components/LinearAcceleration.hh>
#include <gz/sim/components/LinearVelocity.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/World.hh>

#include <IncidentWaves/IncWaveState.hpp>
#include <LatentData/LatentData.hpp>

#include <FreeSurfaceHydrodynamics/FS_Hydrodynamics.hpp>
#include <FreeSurfaceHydrodynamics/LinearIncidentWave.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>

namespace buoy_gazebo
{

  // static bool WBI_DBG_FLAG{false};
  static bool WBI_DBG_FLAG{true};
#define wbidbg if (WBI_DBG_FLAG) gzdbg

  class WaveBodyInteractionsPrivate
  {
  public:
    /// \brief Model interface
    gz::sim::Model model{gz::sim::kNullEntity};

    /// \brief Link entity
    gz::sim::Entity linkEntity;

    /// \brief Incident wave implementation
    //  std::shared_ptr<LinearIncidentWave> Inc =
    //  std::make_shared<LinearIncidentWave> (); LinearIncidentWave Inc;

    /// \brief  Free-Surface hydrodynamics implementation
    FS_HydroDynamics FloatingBody;

    /// \brief Location of Waterplane in Link Frame
    gz::math::Vector3d WaterplaneOrigin;

    /// \brief Pose of Waterplane (CS p) in Link Frame (CS b)
    gz::math::Pose3<double> b_Pose_p;

    gz::sim::Entity IncWaveEntity{gz::sim::kNullEntity};
  };

  //////////////////////////////////////////////////
  WaveBodyInteractions::WaveBodyInteractions()
      : dataPtr(std::make_unique<WaveBodyInteractionsPrivate>()) {}

  /////////////////////////////////////////////////
  double SdfParamDouble(
      const std::shared_ptr<const sdf::Element> &_sdf,
      const std::string &_field, double _default)
  {
    return _sdf->Get<double>(_field, _default).first;
  }

  //////////////////////////////////////////////////
  void WaveBodyInteractions::Configure(
      const gz::sim::Entity &_entity,
      const std::shared_ptr<const sdf::Element> &_sdf,
      gz::sim::EntityComponentManager &_ecm,
      gz::sim::EventManager & /*_eventMgr*/)
  {
    this->dataPtr->model = gz::sim::Model(_entity);
    if (!this->dataPtr->model.Valid(_ecm))
    {
      gzerr
          << "WaveBodyInteractions plugin should be attached to a model entity. "
          << "Failed to initialize." << std::endl;
      return;
    }

    // Get params from SDF.
    if (!_sdf->HasElement("LinkName"))
    {
      gzerr << "You musk specify a <LinkName> for the wavebodyinteraction "
               "plugin to act upon"
            << "Failed to initialize." << std::endl;
      return;
    }
    auto linkName = _sdf->Get<std::string>("LinkName");

    WBI_DBG_FLAG = _sdf->Get<bool>("debug", false).first;

    this->dataPtr->linkEntity = this->dataPtr->model.LinkByName(_ecm, linkName);
    if (!_ecm.HasEntity(this->dataPtr->linkEntity))
    {
      gzerr << "Link name" << linkName << "does not exist";
      return;
    }

    gz::sim::Link baseLink(this->dataPtr->linkEntity);

    baseLink.EnableAccelerationChecks(_ecm, true);
    baseLink.EnableVelocityChecks(_ecm, true);

    // Get world and gravity
    gz::sim::Entity worldEntity =
        _ecm.EntityByComponents(gz::sim::components::World());
    auto gravity = _ecm.Component<gz::sim::components::Gravity>(worldEntity);
    this->dataPtr->FloatingBody.SetGravity(-gravity->Data()[2]);

    double S = SdfParamDouble(_sdf, "S", 5.47);
    double S11 = SdfParamDouble(_sdf, "S11", 1.37);
    double S22 = SdfParamDouble(_sdf, "S22", 1.37);
    this->dataPtr->FloatingBody.SetWaterplane(S, S11, S22);

    double COB_x = SdfParamDouble(_sdf, "COB_x", 0.0);
    double COB_y = SdfParamDouble(_sdf, "COB_y", 0.0);
    double COB_z = SdfParamDouble(_sdf, "COB_z", -0.18);
    this->dataPtr->FloatingBody.SetCOB(COB_x, COB_y, COB_z);
    double Vol = SdfParamDouble(_sdf, "Vol", 1.75);
    this->dataPtr->FloatingBody.SetVolume(Vol);

    double WaterplaneOrigin_x = SdfParamDouble(_sdf, "WaterplaneOrigin_x", 0.0);
    double WaterplaneOrigin_y = SdfParamDouble(_sdf, "WaterplaneOrigin_y", 0.0);
    double WaterplaneOrigin_z = SdfParamDouble(_sdf, "WaterplaneOrigin_z", 2.45);
    this->dataPtr->b_Pose_p.Set(
        WaterplaneOrigin_x, WaterplaneOrigin_y,
        WaterplaneOrigin_z, 0.0, 0.0, 0.0);

    std::string hydro_coeff_uri_string =
        _sdf->Get<std::string>("hydro_coeffs_uri");
    gz::common::URI hydro_coeff_uri(hydro_coeff_uri_string);

    std::string HydrodynamicsBaseFilename;
    if (!hydro_coeff_uri.Scheme().compare("package"))
    {
      std::string delimiter = "/";
      std::string path = hydro_coeff_uri.Path().Str();
      std::string package_share_dir = path.substr(0, path.find(delimiter));
      std::string base_filenm = path.substr(path.find(delimiter), path.length());
      HydrodynamicsBaseFilename =
          ament_index_cpp::get_package_share_directory(package_share_dir) +
          base_filenm;
    }
    else
    {
      gzerr << "Only package: URI scheme has been implemented" << std::endl;
      return;
    }

    this->dataPtr->FloatingBody.ReadWAMITData_FD(HydrodynamicsBaseFilename);
    this->dataPtr->FloatingBody.ReadWAMITData_TD(HydrodynamicsBaseFilename);
  }

  //////////////////////////////////////////////////
  void WaveBodyInteractions::PreUpdate(
      const gz::sim::UpdateInfo &_info,
      gz::sim::EntityComponentManager &_ecm)
  {
    GZ_PROFILE("#WaveBodyInteractions::PreUpdate");
    // Nothing left to do if paused.
    if (_info.paused)
    {
      return;
    }

    auto SimTime = std::chrono::duration<double>(_info.simTime).count();

    // \TODO(anyone): Support rewind
    if (_info.dt < std::chrono::steady_clock::duration::zero())
    {
      gzwarn
          << "Detected jump back in time ["
          << std::chrono::duration_cast<std::chrono::seconds>(_info.dt).count()
          << "s]. System may not work properly." << std::endl;
    }

    // Retrieve pointer to Incident Wave from ECM, and assign to Floating Body
    //  TODO:  THis maybe can/should just be done once in Configure above, or at first time-step here.
    this->dataPtr->IncWaveEntity =
        _ecm.EntityByComponents(gz::sim::components::Name("IncidentWaves"));
    buoy_gazebo::IncWaveState inc_wave_state;
    if (_ecm.EntityHasComponentType(
            this->dataPtr->IncWaveEntity,
            buoy_gazebo::components::IncWaveState().TypeId()))
    {
      auto inc_wave_state_comp =
          _ecm.Component<buoy_gazebo::components::IncWaveState>(
              this->dataPtr->IncWaveEntity);
      inc_wave_state = buoy_gazebo::IncWaveState(inc_wave_state_comp->Data());
      const std::shared_ptr<IncidentWave> Inc(dynamic_cast<IncidentWave *>(new LinearIncidentWave(
          inc_wave_state.Inc)));
      this->dataPtr->FloatingBody.AssignIncidentWave(Inc);
    }

    // Must set timestep size for FloatingBody AFTER assigning incident wave pointer
    if (_info.iterations == 1)
    { // First iteration, set timestep size.
      double dt = std::chrono::duration<double>(_info.dt).count();
      dataPtr->FloatingBody.SetTimestepSize(dt);
      wbidbg << " Set Wave Forcing timestep size:  dt = " << dt << std::endl;
    }

    gz::sim::Link baseLink(this->dataPtr->linkEntity);

    wbidbg << std::endl
           << std::endl
           << std::endl;
    wbidbg << "baseLink.Name = " << baseLink.Name(_ecm).value() << std::endl;

    // Coordinate System notation.
    //   b = body frame of the floating body,
    //       located at the very bottom of the bridle where the PTO attaches.
    //   p = coordinate system attached to the floating body,
    //       parallel to b but located at the stil-water waterplane height.
    //   u = coordinate system at the location of the floating body, but sitting on
    //       the undisturbed free surface, and parallel to the floating bodies yaw direction.

    auto w_xdot_b = baseLink.WorldLinearVelocity(_ecm).value();
    auto w_omega_b = baseLink.WorldAngularVelocity(_ecm).value();
    auto w_xddot_b = baseLink.WorldLinearAcceleration(_ecm).value();
    auto w_omegadot_b = baseLink.WorldAngularAcceleration(_ecm).value();
    wbidbg << "w_xdot_b = " << w_xdot_b << std::endl;
    wbidbg << "w_omega_b = " << w_omega_b << std::endl;
    wbidbg << "w_xddot_b = " << w_xddot_b << std::endl;
    wbidbg << "w_omegadot_b = " << w_omegadot_b << std::endl;
    wbidbg << std::endl;

    auto w_Pose_b = gz::sim::worldPose(this->dataPtr->linkEntity, _ecm);
    auto w_Pose_p = w_Pose_b * this->dataPtr->b_Pose_p;
    wbidbg << "w_Pose_b = " << w_Pose_b << std::endl;
    wbidbg << "w_Pose_p = " << w_Pose_p << std::endl;
    wbidbg << "b_Pose_p = " << this->dataPtr->b_Pose_p << std::endl;
    wbidbg << std::endl;

    // Compute linear and angular velocities of waterplane coordinate system 
    //  (which is rigidly attached the the buoy) in world cooordintes.
    gz::math::Vector3<double> w_xdot_p = 
                  baseLink.WorldLinearVelocity(_ecm, this->dataPtr->b_Pose_p.Pos()).value();
    wbidbg << "w_xdot_p = " << w_xdot_p << std::endl;
    gz::math::Vector3<double> w_omega_p = 
                  this->dataPtr->b_Pose_p.Rot().RotateVector(w_omega_b); 
    wbidbg << "w_omega_p = " << w_omega_p << std::endl;

    // Compute accelerations of waterplace coordinate system (rigidly attached the the buoy) 
    //  in world cooordintes
    gz::math::Vector3<double> w_xddot_p =
        w_xddot_b +
        w_omegadot_b.Cross(w_Pose_b.Rot() * this->dataPtr->b_Pose_p.Pos()) +
        w_omega_b.Cross(
            w_omega_b.Cross(w_Pose_b.Rot() * this->dataPtr->b_Pose_p.Pos()));
    wbidbg << "w_xddot_p = " << w_xddot_p << std::endl;

    gz::math::Vector3<double> w_omegadot_p = 
                   this->dataPtr->b_Pose_p.Rot().RotateVector(w_omegadot_b);
    wbidbg << "w_omegadot_p = " << w_omegadot_p << std::endl << std::endl;

    // At this point the position, linear and angular velocities, 
    //   and the linear and angular accelerations of the buoy water-plane 
    //   coordinate system has been determine in the world frame.
    inc_wave_state.x = w_Pose_p.X();
    inc_wave_state.y = w_Pose_p.Y();

    wbidbg << "Buoyancy Forces" << std::endl;
    // FloatingBody.BuoyancyForce method expects to recieve as an input the position and euler 
    //  angles of the floating body relative to the undisturbed floating body in a coordinate 
    //  system located at the waterplane. The surge, sway, and yaw positions are not used in 
    //  the buoyancy calculation

    // Create a coordinate system located on the undisturbed free surface (u),
    //  at the location of the floating body, with the same yaw angle but without any roll or pitch.

    gz::math::Pose3<double> w_Pose_u(w_Pose_p.X(), w_Pose_p.Y(), 0.0, 0.0, 0.0, w_Pose_p.Yaw());
    wbidbg << "w_Pose_u = " << w_Pose_u << std::endl;

    auto u_Pose_p = w_Pose_u.Inverse() * w_Pose_p;
    wbidbg << "u_Pose_p = " << u_Pose_p << std::endl;

    Eigen::VectorXd x(6);
    x << u_Pose_p.X(), u_Pose_p.Y(), u_Pose_p.Z(), u_Pose_p.Roll(),
        u_Pose_p.Pitch(), u_Pose_p.Yaw();
    wbidbg << "x(6) = " << x.transpose() << std::endl;
    Eigen::VectorXd BuoyancyForce(6);
    BuoyancyForce = this->dataPtr->FloatingBody.BuoyancyForce(x);
    wbidbg << "Buoyancy Force at waterplane = " << BuoyancyForce.transpose()
           << std::endl;

    // Compute Buoyancy Force
    gz::math::Vector3d u_FBp(BuoyancyForce(0), BuoyancyForce(1), BuoyancyForce(2));
    gz::math::Vector3d u_MBp(BuoyancyForce(3), BuoyancyForce(4), BuoyancyForce(5));
    wbidbg << "u_FBp = " << u_FBp << std::endl;
    wbidbg << "u_MBp = " << u_MBp << std::endl;
    auto w_FBp = w_Pose_u.Rot().RotateVector(u_FBp);
    auto w_MBp = w_Pose_u.Rot().RotateVector(u_MBp);
    wbidbg << "w_FBp = " << w_FBp << std::endl;
    wbidbg << "w_MBp = " << w_MBp << std::endl
           << std::endl
           << std::endl;

    wbidbg << "Radiation Forces" << std::endl;
    gz::math::Vector3<double> u_xddot_p = w_Pose_u.Rot().Inverse() * w_xddot_p;
    gz::math::Vector3<double> u_omegadot_p = w_Pose_u.Rot().Inverse() * w_omegadot_p;
    wbidbg << "u_xddot_p = " << u_xddot_p << std::endl;
    wbidbg << "u_xddot_p = " << u_omegadot_p << std::endl;

    // Compute Memory part of Radiation Force based on accelerations in the body
    // frame, result is in body frame
    Eigen::VectorXd xddot(6);
    xddot << u_xddot_p.X(), u_xddot_p.Y(), u_xddot_p.Z(), u_omegadot_p.X(),
        u_omegadot_p.Y(), u_omegadot_p.Z();

    wbidbg << "xddot = " << xddot.transpose() << std::endl;
    Eigen::VectorXd MemForce(6);
    // Note negative sign below:
    //   FS_Hydrodynamics returns force required
    //   move body in prescribed way, force of water on body is opposite.
    MemForce = -this->dataPtr->FloatingBody.RadiationForce(xddot);
    wbidbg << " MemForce at Waterplane = " << MemForce.transpose() << std::endl;
    gz::math::Vector3d u_FRp(MemForce(0), MemForce(1), MemForce(2));
    gz::math::Vector3d u_MRp(MemForce(3), MemForce(4), MemForce(5));

    auto w_FRp = w_Pose_u.Rot().RotateVector(u_FRp);
    auto w_MRp = w_Pose_u.Rot().RotateVector(u_MRp);
    wbidbg << "w_FRp = " << w_FRp << std::endl;
    wbidbg << "w_MRp = " << w_MRp << std::endl
           << std::endl
           << std::endl;

    wbidbg << "Exciting Forces" << std::endl;
    Eigen::VectorXd ExtForce(6);
    ExtForce = this->dataPtr->FloatingBody.ExcitingForce(0.0, 0.0, x(5));
    wbidbg << "Exciting Force = " << ExtForce.transpose() << std::endl;
    gz::math::Vector3d u_FEp(ExtForce(0), ExtForce(1), ExtForce(2));
    gz::math::Vector3d u_MEp(ExtForce(3), ExtForce(4), ExtForce(5));
    auto w_FEp = w_Pose_u.Rot().RotateVector(u_FEp);
    auto w_MEp = w_Pose_u.Rot().RotateVector(u_MEp);
    wbidbg << "w_FEp = " << w_FEp << std::endl;
    wbidbg << "w_MEp = " << w_MEp << std::endl;

    // Apply wrench at center of undisturbed waterplane area,
    //   which is where they hydrodynamic forces and moments are computed.
    baseLink.AddWorldWrench(_ecm, w_FBp + w_FRp + w_FEp, w_MBp + w_MRp + w_MEp, 
                                                    this->dataPtr->b_Pose_p.Pos());

    // push buoy x-y location back to incident wave plugin, temporary.
    if (this->dataPtr->IncWaveEntity != gz::sim::kNullEntity)
    {
      _ecm.SetComponentData<buoy_gazebo::components::IncWaveState>(
          this->dataPtr->IncWaveEntity, inc_wave_state);
    }

    buoy_gazebo::LatentData latent_data;
    if (_ecm.EntityHasComponentType(
            this->dataPtr->model.Entity(),
            buoy_gazebo::components::LatentData().TypeId()))
    {
      auto latent_data_comp =
          _ecm.Component<buoy_gazebo::components::LatentData>(this->dataPtr->model.Entity());

      latent_data = buoy_gazebo::LatentData(latent_data_comp->Data());
    }

    latent_data.wave_body.valid = true;
    latent_data.wave_body.pose = w_Pose_p;
    latent_data.wave_body.twist =
        gz::math::Pose3<double>(
            w_xdot_p.X(), w_xdot_p.Y(), w_xdot_p.Z(),
            w_omega_p.X(), w_omega_p.Y(), w_omega_p.Z());
    latent_data.wave_body.buoyant_force = w_FBp;
    latent_data.wave_body.buoyant_moment = w_MBp;
    latent_data.wave_body.buoyancy_total_power = w_FBp.Dot(w_xdot_p) + w_MBp.Dot(w_omega_p);
    latent_data.wave_body.radiation_force = w_FRp;
    latent_data.wave_body.radiation_moment = w_MRp;
    latent_data.wave_body.radiation_total_power = w_FRp.Dot(w_xdot_p) + w_MRp.Dot(w_omega_p);
    latent_data.wave_body.exciting_force = w_FEp;
    latent_data.wave_body.exciting_moment = w_MEp;
    latent_data.wave_body.excitation_total_power = w_FEp.Dot(w_xdot_p) + w_MEp.Dot(w_omega_p);

    _ecm.SetComponentData<buoy_gazebo::components::LatentData>(
        this->dataPtr->model.Entity(),
        latent_data);
  }

  //////////////////////////////////////////////////
  void WaveBodyInteractions::Update(
      const gz::sim::UpdateInfo &_info,
      gz::sim::EntityComponentManager &_ecm)
  {
    GZ_PROFILE("#WaveBodyInteractions::Update");
    // Nothing left to do if paused.
    if (_info.paused)
    {
      return;
    }
  }

  //////////////////////////////////////////////////
  void WaveBodyInteractions::PostUpdate(
      const gz::sim::UpdateInfo &_info,
      const gz::sim::EntityComponentManager &_ecm)
  {
    GZ_PROFILE("#WaveBodyInteractions::PostUpdate");
    // Nothing left to do if paused.
    if (_info.paused)
    {
      return;
    }
  }

} // namespace buoy_gazebo

GZ_ADD_PLUGIN(
    buoy_gazebo::WaveBodyInteractions, gz::sim::System,
    buoy_gazebo::WaveBodyInteractions::ISystemConfigure,
    buoy_gazebo::WaveBodyInteractions::ISystemPreUpdate,
    buoy_gazebo::WaveBodyInteractions::ISystemUpdate,
    buoy_gazebo::WaveBodyInteractions::ISystemPostUpdate);
