#ifndef MOBI_PLUGINS__GRASP_UTILS_HH_
#define MOBI_PLUGINS__GRASP_UTILS_HH_

#include <gz/sim/components.hh>
#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/transport/Node.hh>

namespace mobi_plugins
{

namespace grasp_utils
{
void attach_to_eef(
  gz::transport::Node::Publisher& publisher,
  gz::sim::EntityComponentManager &_ecm,
  const gz::sim::Entity& detachable_joint_entity,
  const std::string& parent_link_entity_name,
  const gz::sim::Entity& child_link_entity);

void detach_from_eef(
  gz::sim::EntityComponentManager &_ecm,
  const gz::sim::Entity& detachable_joint_entity);

/**
 * @brief Retrieves force magnitud applied on a joint.
 *
 * @param ecm The EntityComponentManager of the given simulation instance.
 * @param joint_entity The joint entity to read force from.
 */
double get_force_magnitude(
  const gz::sim::EntityComponentManager &ecm,
  const gz::sim::Entity& joint_entity);

}  // grasp_utils

}  // mobi_plugins

#endif  // MOBI_PLUGINS__GRASP_UTILS_HH_