#include "stem_break_plugin/grasp_utils.hh"

namespace mobi_plugins
{

namespace grasp_utils
{

void attach_to_eef(
  gz::transport::Node::Publisher& publisher,
  gz::sim::EntityComponentManager &_ecm,
  const gz::sim::Entity& detachable_joint_entity,
  const std::string& parent_link_entity_name,
  const gz::sim::Entity& child_link_entity)
{
  auto parent_link_entity = _ecm.EntityByComponents(
    gz::sim::components::Link(), gz::sim::components::Name(parent_link_entity_name));

  _ecm.CreateComponent(
    detachable_joint_entity,
    gz::sim::components::DetachableJoint({parent_link_entity, child_link_entity, "fixed"}));
  _ecm.CreateComponent(
    detachable_joint_entity,
    gz::sim::components::Name("eef_to_apple"));
  gz::msgs::StringMsg detachedStateMsg;
  detachedStateMsg.set_data("attached");

  publisher.Publish(detachedStateMsg);
}

void detach_from_eef(
  gz::sim::EntityComponentManager &_ecm,
  const gz::sim::Entity& detachable_joint_entity)
{
  _ecm.RequestRemoveEntity(detachable_joint_entity, true);
}

double get_force_magnitude(
  const gz::sim::EntityComponentManager &ecm,
  const gz::sim::Entity& joint_entity)
{
  const auto* wrench = ecm.Component<gz::sim::components::JointTransmittedWrench>(joint_entity);

  const auto &force = wrench->Data().force();
  double magnitude = std::sqrt(
    force.x() * force.x() +
    force.y() * force.y() +
    force.z() * force.z());

  return magnitude;
}

}  // grasp_utils

}  // mobi_plugins