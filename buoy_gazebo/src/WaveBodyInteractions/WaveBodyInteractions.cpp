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

//static bool WBI_DBG_FLAG{false};
static bool WBI_DBG_FLAG{true};
#define wbidbg  if (WBI_DBG_FLAG) gzdbg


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
  const std::shared_ptr<const sdf::Element> & _sdf,
  const std::string & _field, double _default)
{
  return _sdf->Get<double>(_field, _default).first;
}

//////////////////////////////////////////////////
void WaveBodyInteractions::Configure(
  const gz::sim::Entity & _entity,
  const std::shared_ptr<const sdf::Element> & _sdf,
  gz::sim::EntityComponentManager & _ecm,
  gz::sim::EventManager & /*_eventMgr*/)
{
  this->dataPtr->model = gz::sim::Model(_entity);
  if (!this->dataPtr->model.Valid(_ecm)) {
    gzerr
      << "WaveBodyInteractions plugin should be attached to a model entity. "
      << "Failed to initialize." << std::endl;
    return;
  }

  // Get params from SDF.
  if (!_sdf->HasElement("LinkName")) {
    gzerr << "You musk specify a <LinkName> for the wavebodyinteraction "
      "plugin to act upon"
          << "Failed to initialize." << std::endl;
    return;
  }
  auto linkName = _sdf->Get<std::string>("LinkName");

  WBI_DBG_FLAG = _sdf->Get<bool>("debug", false).first;

  this->dataPtr->linkEntity = this->dataPtr->model.LinkByName(_ecm, linkName);
  if (!_ecm.HasEntity(this->dataPtr->linkEntity)) {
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
  if (!hydro_coeff_uri.Scheme().compare("package")) {
    std::string delimiter = "/";
    std::string path = hydro_coeff_uri.Path().Str();
    std::string package_share_dir = path.substr(0, path.find(delimiter));
    std::string base_filenm = path.substr(path.find(delimiter), path.length());
    HydrodynamicsBaseFilename =
      ament_index_cpp::get_package_share_directory(package_share_dir) +
      base_filenm;
  } else {
    gzerr << "Only package: URI scheme has been implemented" << std::endl;
    return;
  }

  this->dataPtr->FloatingBody.ReadWAMITData_FD(HydrodynamicsBaseFilename);
  this->dataPtr->FloatingBody.ReadWAMITData_TD(HydrodynamicsBaseFilename);
}

//////////////////////////////////////////////////
void WaveBodyInteractions::PreUpdate(
  const gz::sim::UpdateInfo & _info,
  gz::sim::EntityComponentManager & _ecm)
{
  GZ_PROFILE("#WaveBodyInteractions::PreUpdate");
  // Nothing left to do if paused.
  if (_info.paused) {
    return;
  }

  auto SimTime = std::chrono::duration<double>(_info.simTime).count();

  // \TODO(anyone): Support rewind
  if (_info.dt < std::chrono::steady_clock::duration::zero()) {
    gzwarn
      << "Detected jump back in time ["
      << std::chrono::duration_cast<std::chrono::seconds>(_info.dt).count()
      << "s]. System may not work properly." << std::endl;
  }

  // Retrieve pointer to Incident Wave from ECM, and assign to Floating Body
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
  if (_info.iterations == 1) {  // First iteration, set timestep size.
    double dt = std::chrono::duration<double>(_info.dt).count();
    dataPtr->FloatingBody.SetTimestepSize(dt);
    wbidbg << " Set Wave Forcing timestep size:  dt = " << dt << std::endl;
  }

  gz::sim::Link baseLink(this->dataPtr->linkEntity);

  wbidbg << std::endl << std::endl << std::endl;
  wbidbg << "baseLink.Name = " << baseLink.Name(_ecm).value() << std::endl;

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

  // Compute linear and angular velocities of waterplane coordinate system (rigidly attached the the buoy) in world cooordintes
  gz::math::Vector3<double> w_xdot_p = baseLink.WorldLinearVelocity(_ecm,this->dataPtr->b_Pose_p.Pos()).value();
  wbidbg << "w_xdot_p = " << w_xdot_p << std::endl;
  gz::math::Vector3<double> w_omega_p = this->dataPtr->b_Pose_p.Rot().RotateVector(w_omega_b);    // Waterplane Coord sys is parallel to body C.S.
  wbidbg << "w_omega_p = " << w_omega_p << std::endl;

  // Compute accelerations of waterplace coordinate system (rigidly attached the the buoy) in world cooordintes
  gz::math::Vector3<double> w_xddot_p =
    w_xddot_b +
    w_omegadot_b.Cross(w_Pose_b.Rot() * this->dataPtr->b_Pose_p.Pos()) +
    w_omega_b.Cross(
    w_omega_b.Cross(w_Pose_b.Rot() * this->dataPtr->b_Pose_p.Pos()));
  wbidbg << "w_xddot_p = " << w_xddot_p << std::endl;

  gz::math::Vector3<double> w_omegadot_p = this->dataPtr->b_Pose_p.Rot().RotateVector(w_omegadot_b);    // Waterplane Coord sys is parallel to body C.S.
  wbidbg << "w_omegadot_p = " << w_omegadot_p << std::endl;
  wbidbg <<  std::endl;
  // At this point the position, linear and angular velocities, and the linear and angular acceleratoins of the buoy water-plane coordinate system has been determine in the world frame.
  inc_wave_state.x = w_Pose_p.X();
  inc_wave_state.y = w_Pose_p.Y();


  wbidbg << "Buoyancy Forces" << std::endl;
  // Compute Buoyancy Force
  // FloatingBody.BuoyancyForce method expects to recieve as an input the position and euler angles of the floating body 
  //   relative to the undisturbed floating body in a coordinate system located at the waterplane. 
  //   The surge, sway, and yaw positions are not used in the buoyancy calculation

  // Create a coordinate system located on the undisturbed free surface, at the location of the floating body, with the same yaw angle, but without any roll or pitch.

  gz::math::Pose3<double> w_Pose_u(w_Pose_p.X(),w_Pose_p.Y(),0.0,0.0,0.0,w_Pose_p.Yaw());
  wbidbg << "w_Pose_u = " << w_Pose_u << std::endl;

  auto u_Pose_p = w_Pose_u.Inverse()*w_Pose_p;
  wbidbg << "u_Pose_p = " << u_Pose_p << std::endl;

  Eigen::VectorXd x2(6);
  x2 << u_Pose_p.X(), u_Pose_p.Y(), u_Pose_p.Z(), u_Pose_p.Roll(),
    u_Pose_p.Pitch(), u_Pose_p.Yaw();
  wbidbg << "x2(6) = " << x2.transpose() << std::endl;
  Eigen::VectorXd BuoyancyForce2(6);
  BuoyancyForce2 = this->dataPtr->FloatingBody.BuoyancyForce(x2);
  wbidbg << "Buoyancy Force2 at waterplane = " << BuoyancyForce2.transpose()
         << std::endl;

  // Compute Buoyancy Force
  gz::math::Vector3d u_FBp(BuoyancyForce2(0), BuoyancyForce2(1), BuoyancyForce2(2));
  gz::math::Vector3d u_MBp(BuoyancyForce2(3), BuoyancyForce2(4), BuoyancyForce2(5));
  wbidbg << "u_FBp = " << u_FBp << std::endl;
  wbidbg << "u_MBp = " << u_MBp << std::endl;
  auto w_FBp2 = w_Pose_u.Rot().RotateVector(u_FBp); 
  auto w_MBp2 = w_Pose_u.Rot().RotateVector(u_MBp); 
   wbidbg << "w_FBp2 = " << w_FBp2 << std::endl;
   wbidbg << "w_MBp2 = " << w_MBp2 << std::endl;
  //// Move force and moment to origin of floating body.
  //auto w_FBb2 = this->dataPtr->b_Pose_p.Rot().RotateVector(w_FBp2);
  //auto w_MBb2 = w_MBp2 +  (w_Pose_b.Rot().RotateVector(this->dataPtr->b_Pose_p.Pos())).Cross(w_FBp2);
  // wbidbg << "w_FBb2 = " << w_FBb2 << std::endl;
  // wbidbg << "w_MBb2 = " << w_MBb2 << std::endl;

  wbidbg << std::endl;


  Eigen::VectorXd x(6);
  x << w_Pose_p.X(), w_Pose_p.Y(), w_Pose_p.Z(), w_Pose_p.Roll(),
    w_Pose_p.Pitch(), w_Pose_p.Yaw();
    /*
  wbidbg << "x(6) = " << x.transpose() << std::endl;
  Eigen::VectorXd BuoyancyForce(6);
  BuoyancyForce = this->dataPtr->FloatingBody.BuoyancyForce(x);
  wbidbg << "Buoyancy Force at waterplane = " << BuoyancyForce.transpose()
         << std::endl;

  // Compute Buoyancy Force
  gz::math::Vector3d w_FBp(BuoyancyForce(0), BuoyancyForce(1), BuoyancyForce(2));
  // Needs to be adjusted for yaw only
  gz::math::Vector3d w_MBp(
    cos(x(5)) * BuoyancyForce(3) - sin(x(5)) * BuoyancyForce(4),
    sin(x(5)) * BuoyancyForce(3) + cos(x(5)) * BuoyancyForce(4),
    BuoyancyForce(5));    // Needs to be adjusted for yaw only
   wbidbg << "w_MBp = " << w_MBp << std::endl;
  // Add contribution due to force offset from origin
  w_MBp +=
    (w_Pose_b.Rot().RotateVector(this->dataPtr->b_Pose_p.Pos())).Cross(w_FBp);
  wbidbg << "Buoyancy: applied force = " << w_FBp << std::endl;
  wbidbg << "Buoyancy: applied moment = " << w_MBp << std::endl;
*/
  
  wbidbg << std::endl;
  wbidbg << std::endl;
  wbidbg << "Radiation Forces" << std::endl;

  /*
  gz::math::Vector3<double> p_xddot_p = w_Pose_p.Rot().Inverse() * w_xddot_p;
  gz::math::Vector3<double> p_omegadot_p = w_Pose_p.Rot().Inverse() * w_omegadot_p;
  wbidbg << "p_xddot_p = " << p_xddot_p << std::endl;
  wbidbg << "p_xddot_p = " << p_omegadot_p << std::endl;

  // Compute Memory part of Radiation Force based on accelerations in the body
  // frame, result is in body frame
  Eigen::VectorXd xddot2(6);
  xddot2 << p_xddot_p.X(), p_xddot_p.Y(), p_xddot_p.Z(), p_omegadot_p.X(),
    p_omegadot_p.Y(), p_omegadot_p.Z();

  wbidbg << "xddot2 = " << xddot2.transpose() << std::endl;
  Eigen::VectorXd MemForce2(6);
  // Note negative sign, FS_Hydrodynamics returns force required to move body in
  // prescribed way,
  //  force of water on body is opposite.
  MemForce2 = -this->dataPtr->FloatingBody.RadiationForce(xddot2);
  wbidbg << " MemForce at Waterplane 2 = " << MemForce2.transpose() << std::endl;
  gz::math::Vector3d p_FRp2(MemForce2(0), MemForce2(1), MemForce2(2));
  gz::math::Vector3d p_MRp2(MemForce2(3), MemForce2(4), MemForce2(5));
   wbidbg << "p_FRp2 = " << p_FRp2 << std::endl;
   wbidbg << "p_MRp2 = " << p_MRp2 << std::endl;


  auto w_FRp2 = w_Pose_p.Rot().RotateVector(p_FRp2); 
  auto w_MRp2 = w_Pose_p.Rot().RotateVector(p_MRp2); 
   wbidbg << "w_FRp2 = " << w_FRp2 << std::endl;
   wbidbg << "w_MRp2 = " << w_MRp2 << std::endl;
  // Move force and moment to origin of floating body.
  auto w_FRb2 = this->dataPtr->b_Pose_p.Rot().RotateVector(w_FRp2);
  auto w_MRb2 = w_MRp2 +  (w_Pose_b.Rot().RotateVector(this->dataPtr->b_Pose_p.Pos())).Cross(w_FRp2);
   wbidbg << "w_FRb2 = " << w_FRb2 << std::endl;
   wbidbg << "w_MRb2 = " << w_MRb2 << std::endl;
*/


  gz::math::Vector3<double> u_xddot_p = w_Pose_u.Rot().Inverse() * w_xddot_p;
  gz::math::Vector3<double> u_omegadot_p = w_Pose_u.Rot().Inverse() * w_omegadot_p;
  wbidbg << "u_xddot_p = " << u_xddot_p << std::endl;
  wbidbg << "u_xddot_p = " << u_omegadot_p << std::endl;

  // Compute Memory part of Radiation Force based on accelerations in the body
  // frame, result is in body frame
  Eigen::VectorXd xddot3(6);
  xddot3 << u_xddot_p.X(), u_xddot_p.Y(), u_xddot_p.Z(), u_omegadot_p.X(),
    u_omegadot_p.Y(), u_omegadot_p.Z();

  wbidbg << "xddot3 = " << xddot3.transpose() << std::endl;
  Eigen::VectorXd MemForce3(6);
  // Note negative sign, FS_Hydrodynamics returns force required to move body in
  // prescribed way,
  //  force of water on body is opposite.
  MemForce3 = -this->dataPtr->FloatingBody.RadiationForce(xddot3);
  wbidbg << " MemForce at Waterplane 3 = " << MemForce3.transpose() << std::endl;
  gz::math::Vector3d u_FRp3(MemForce3(0), MemForce3(1), MemForce3(2));
  gz::math::Vector3d u_MRp3(MemForce3(3), MemForce3(4), MemForce3(5));


  auto w_FRp3 = w_Pose_u.Rot().RotateVector(u_FRp3); 
  auto w_MRp3 = w_Pose_u.Rot().RotateVector(u_MRp3); 
   wbidbg << "w_FRp3 = " << w_FRp3 << std::endl;
   wbidbg << "w_MRp3 = " << w_MRp3 << std::endl;
  // Move force and moment to origin of floating body.
  auto w_FRb3 = this->dataPtr->b_Pose_p.Rot().RotateVector(w_FRp3);
  auto w_MRb3 = w_MRp3 +  (w_Pose_b.Rot().RotateVector(this->dataPtr->b_Pose_p.Pos())).Cross(w_FRp3);
   wbidbg << "w_FRb3 = " << w_FRb3 << std::endl;
   wbidbg << "w_MRb3 = " << w_MRb3 << std::endl;


/*
  gz::math::Vector3<double> b_xddot_p = w_Pose_p.Rot().Inverse() * w_xddot_p;
  gz::math::Vector3<double> b_omegadot_p = w_Pose_b.Rot().Inverse() * w_omegadot_p;
  // Compute Memory part of Radiation Force based on accelerations in the body
  // frame, result is in body frame
  Eigen::VectorXd xddot(6);
  xddot << b_xddot_p.X(), b_xddot_p.Y(), b_xddot_p.Z(), b_omegadot_p.X(),
    b_omegadot_p.Y(), b_omegadot_p.Z();

  wbidbg << "xddot = " << xddot.transpose() << std::endl;
  Eigen::VectorXd MemForce(6);
  // Note negative sign, FS_Hydrodynamics returns force required to move body in
  // prescribed way,
  //  force of water on body is opposite.
  MemForce = -this->dataPtr->FloatingBody.RadiationForce(xddot);
  wbidbg << " MemForce at Waterplane = " << MemForce.transpose() << std::endl;
  gz::math::Vector3d w_FRp(MemForce(0), MemForce(1), MemForce(2));
  wbidbg << "Radiation: applied force  = " << w_FRp << std::endl;
  // Needs to be adjusted for yaw only becaues of small pitch/roll assumption
  gz::math::Vector3d w_MRp(
    1 * (cos(x(5)) * MemForce(3) - sin(x(5)) * MemForce(4)),
    1 * (sin(x(5)) * MemForce(3) + cos(x(5)) * MemForce(4)),
    MemForce(5));    // Needs to be adjusted for yaw only

  // Add contribution due to force offset from origin
  w_MRp +=
    (w_Pose_b.Rot().RotateVector(this->dataPtr->b_Pose_p.Pos())).Cross(w_FRp);
  wbidbg << "Radiation: applied moment  = " << w_MRp << std::endl;
*/


  wbidbg << std::endl;
  wbidbg << std::endl;
  wbidbg << "Exciting Forces" << std::endl;
  // Compute Wave Exciting Force
  Eigen::VectorXd ExtForce2(6);
  ExtForce2 = this->dataPtr->FloatingBody.ExcitingForce(0.0,0.0,x(5));
  wbidbg << "Exciting Force 2= " << ExtForce2.transpose() << std::endl;
  gz::math::Vector3d u_FEp2(ExtForce2(0), ExtForce2(1), ExtForce2(2));
  gz::math::Vector3d u_MEp2(ExtForce2(3), ExtForce2(4), ExtForce2(5));
  auto w_FEp2 = w_Pose_u.Rot().RotateVector(u_FEp2); 
  auto w_MEp2 = w_Pose_u.Rot().RotateVector(u_MEp2); 
   wbidbg << "w_FEp2 = " << w_FEp2 << std::endl;
   wbidbg << "w_MEp2 = " << w_MEp2 << std::endl;
  // Move force and moment to origin of floating body.
  auto w_FEb2 = this->dataPtr->b_Pose_p.Rot().RotateVector(w_FEp2);
  auto w_MEb2 = w_MEp2 +  (w_Pose_b.Rot().RotateVector(this->dataPtr->b_Pose_p.Pos())).Cross(w_FEp2);
   wbidbg << "w_FEb2 = " << w_FEb2 << std::endl;
   wbidbg << "w_MEb2 = " << w_MEb2 << std::endl;


  wbidbg << "Exciting: applied force 2 = " << w_FEp2 << std::endl;
  wbidbg << "Exciting: applied moment 2 = " << w_MEp2 << std::endl;

/*
  wbidbg << std::endl;
  // Compute Wave Exciting Force
  Eigen::VectorXd ExtForce(6);
  ExtForce = this->dataPtr->FloatingBody.ExcitingForce();
  wbidbg << "Exciting Force = " << ExtForce.transpose() << std::endl;
  gz::math::Vector3d w_FEp(ExtForce(0), ExtForce(1), ExtForce(2));
  // Needs to be adjusted for yaw only
  gz::math::Vector3d w_MEp(
    1 * (cos(x(5)) * ExtForce(3) - sin(x(5)) * ExtForce(4)),
    1 * (sin(x(5)) * ExtForce(3) + cos(x(5)) * ExtForce(4)),
    ExtForce(5));    // Needs to be adjusted for yaw only

  wbidbg << "Exciting: applied force = " << w_FEp << std::endl;
  wbidbg << "Exciting: applied moment = " << w_MEp << std::endl;

  // Add contribution due to force offset from origin
  w_MEp +=
    (w_Pose_b.Rot().RotateVector(this->dataPtr->b_Pose_p.Pos())).Cross(w_FEp);
*/


//  baseLink.AddWorldWrench(_ecm, w_FBp + w_FRp + w_FEp, w_MBp + w_MRp + w_MEp);
//  baseLink.AddWorldWrench(_ecm, w_FBb2 + w_FRp + w_FEp, w_MBb2 + w_MRp + w_MEp);
  baseLink.AddWorldWrench(_ecm, w_FBp2 + w_FRp3 + w_FEp2, w_MBp2 + w_MRp3 + w_MEp2,this->dataPtr->b_Pose_p.Pos());

  // push buoy x-y location back to incident wave plugin, temporary.
  if (this->dataPtr->IncWaveEntity != gz::sim::kNullEntity) {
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
  latent_data.wave_body.buoyant_force = w_FBp2;
  latent_data.wave_body.buoyant_moment = w_MBp2;
  latent_data.wave_body.buoyancy_total_power = w_FBp2.Dot(w_xdot_p) + w_MBp2.Dot(w_omega_p);
  latent_data.wave_body.radiation_force = w_FRp3;
  latent_data.wave_body.radiation_moment = w_MRp3;
  latent_data.wave_body.radiation_total_power = w_FRp3.Dot(w_xdot_p) + w_MRp3.Dot(w_omega_p);
  latent_data.wave_body.exciting_force = w_FEp2;
  latent_data.wave_body.exciting_moment = w_MEp2;
  latent_data.wave_body.excitation_total_power = w_FEp2.Dot(w_xdot_p) + w_MEp2.Dot(w_omega_p);

  _ecm.SetComponentData<buoy_gazebo::components::LatentData>(
    this->dataPtr->model.Entity(),
    latent_data);
}

//////////////////////////////////////////////////
void WaveBodyInteractions::Update(
  const gz::sim::UpdateInfo & _info,
  gz::sim::EntityComponentManager & _ecm)
{
  GZ_PROFILE("#WaveBodyInteractions::Update");
  // Nothing left to do if paused.
  if (_info.paused) {
    return;
  }
}

//////////////////////////////////////////////////
void WaveBodyInteractions::PostUpdate(
  const gz::sim::UpdateInfo & _info,
  const gz::sim::EntityComponentManager & _ecm)
{
  GZ_PROFILE("#WaveBodyInteractions::PostUpdate");
  // Nothing left to do if paused.
  if (_info.paused) {
    return;
  }
}

}  // namespace buoy_gazebo

GZ_ADD_PLUGIN(
  buoy_gazebo::WaveBodyInteractions, gz::sim::System,
  buoy_gazebo::WaveBodyInteractions::ISystemConfigure,
  buoy_gazebo::WaveBodyInteractions::ISystemPreUpdate,
  buoy_gazebo::WaveBodyInteractions::ISystemUpdate,
  buoy_gazebo::WaveBodyInteractions::ISystemPostUpdate);
