// Copyright 2026 reBot ros2_control contributors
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

#include "rebot_controllers/kdl_gravity.hpp"

#include <memory>
#include <string>
#include <vector>

#include "kdl/rigidbodyinertia.hpp"
#include "kdl/tree.hpp"
#include "kdl_parser/kdl_parser.hpp"

namespace rebot_controllers
{

bool KdlGravity::init(
  const std::string & urdf, const std::string & base_link, const std::string & tip_link,
  const std::vector<std::string> & joint_names, std::string & error,
  double payload_mass, const std::array<double, 3> & payload_com)
{
  KDL::Tree tree;
  if (!kdl_parser::treeFromString(urdf, tree)) {
    error = "cannot parse URDF into a KDL tree";
    return false;
  }
  if (!tree.getChain(base_link, tip_link, chain_)) {
    error = "no kinematic chain from '" + base_link + "' to '" + tip_link + "'";
    return false;
  }
  if (payload_mass < 0.0) {
    error = "payload_mass must be >= 0";
    return false;
  }
  if (payload_mass > 0.0) {
    // Append a fixed segment carrying the lumped payload/finger mass in tip_link frame.
    const KDL::Vector com(payload_com[0], payload_com[1], payload_com[2]);
    const KDL::RigidBodyInertia inertia(payload_mass, com);
    chain_.addSegment(KDL::Segment("payload", KDL::Joint(KDL::Joint::None), KDL::Frame::Identity(),
      inertia));
  }

  // Chain joint names in q-index order (fixed joints carry no q).
  std::vector<std::string> chain_joints;
  for (unsigned int s = 0; s < chain_.getNrOfSegments(); ++s) {
    const KDL::Joint & joint = chain_.getSegment(s).getJoint();
    if (joint.getType() != KDL::Joint::None) {chain_joints.push_back(joint.getName());}
  }

  // Explicit ros2_control order -> chain q-index mapping (never assume the
  // orders coincide).
  map_.assign(joint_names.size(), -1);
  size_t mapped = 0;
  for (size_t i = 0; i < joint_names.size(); ++i) {
    for (size_t c = 0; c < chain_joints.size(); ++c) {
      if (chain_joints[c] == joint_names[i]) {
        map_[i] = static_cast<int>(c);
        ++mapped;
        break;
      }
    }
  }
  if (mapped != chain_joints.size()) {
    error = "chain has " + std::to_string(chain_joints.size()) +
      " joints but only " + std::to_string(mapped) + " were matched by name";
    return false;
  }

  q_.resize(chain_.getNrOfJoints());
  g_.resize(chain_.getNrOfJoints());
  KDL::SetToZero(q_);
  KDL::SetToZero(g_);
  dyn_ = std::make_unique<KDL::ChainDynParam>(chain_, KDL::Vector(0.0, 0.0, -9.81));
  return true;
}

void KdlGravity::compute(const std::vector<double> & positions, std::vector<double> & torques_out)
{
  for (size_t i = 0; i < map_.size(); ++i) {
    if (map_[i] >= 0) {q_(map_[i]) = positions[i];}
  }
  dyn_->JntToGravity(q_, g_);
  for (size_t i = 0; i < map_.size(); ++i) {
    torques_out[i] = map_[i] >= 0 ? g_(map_[i]) : 0.0;
  }
}

}  // namespace rebot_controllers
