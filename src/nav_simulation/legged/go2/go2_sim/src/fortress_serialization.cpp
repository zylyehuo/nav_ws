// Copyright (c) 2026 Yiliang Zhou. Apache-2.0.
// ABI-preserving serialization compatibility for Gazebo Fortress (gazebo6).
// WorldSdf is server-local, matching upstream gz-sim8 components/World.hh.
// https://github.com/gazebosim/gz-sim/blob/gz-sim8/include/gz/sim/components/World.hh
// JointForceCmd must use the existing Gazebo Double_V wire format, just like
// JointPosition / JointVelocity; do not discard commanded forces or logs.
// Scoped to Gazebo by the simulation launch; no system library is overwritten.
#include <sdf/World.hh>
#include <gz/sim/components/Component.hh>
#include <gz/sim/components/Serialization.hh>
#include <vector>

namespace ignition::gazebo::v6::components {
class WorldTag;
class JointForceCmdTag;
class SlipComplianceCmdTag;

template <> void Component<sdf::World, WorldTag>::Serialize(std::ostream &) const {}

template <> void Component<sdf::World, WorldTag>::Deserialize(std::istream &) {}

template <>
void Component<std::vector<double>, JointForceCmdTag>::Serialize(std::ostream &out) const {
  serializers::VectorDoubleSerializer::Serialize(out, this->Data());
}

template <> void Component<std::vector<double>, JointForceCmdTag>::Deserialize(std::istream &in) {
  serializers::VectorDoubleSerializer::Deserialize(in, this->Data());
}

template <>
void Component<std::vector<double>, SlipComplianceCmdTag>::Serialize(std::ostream &out) const {
  serializers::VectorDoubleSerializer::Serialize(out, this->Data());
}

template <>
void Component<std::vector<double>, SlipComplianceCmdTag>::Deserialize(std::istream &in) {
  serializers::VectorDoubleSerializer::Deserialize(in, this->Data());
}
} // namespace ignition::gazebo::v6::components

// Emit the complete component vtables and register the unchanged component
// types, so Gazebo's factory-created GUI instances use these serializers too.
#include <gz/sim/components/World.hh>
#include <gz/sim/components/JointForceCmd.hh>
#include <gz/sim/components/SlipComplianceCmd.hh>
