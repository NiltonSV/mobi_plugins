#ifndef MOBI_PLUGINS__STEM_BREAK_PLUGIN_HH_
#define MOBI_PLUGINS__STEM_BREAK_PLUGIN_HH_

#include <gz/sim/components.hh>
#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>

namespace mobi_plugins
{

class StemBreakPlugin :
  public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate,
  public gz::sim::ISystemPostUpdate
{
public:

  explicit StemBreakPlugin();

  ~StemBreakPlugin() override = default;

  void Configure(const gz::sim::Entity &_entity,
    const std::shared_ptr<const sdf::Element> &_sdf,
    gz::sim::EntityComponentManager &_ecm,
    gz::sim::EventManager &_eventMgr) override;

  void PreUpdate(const gz::sim::UpdateInfo &_info,
    gz::sim::EntityComponentManager &_ecm) override;

  void PostUpdate(const gz::sim::UpdateInfo &_info,
    const gz::sim::EntityComponentManager &_ecm) override;

private:

  void scan_stem_joints(gz::sim::EntityComponentManager &_ecm);

  void attach_detach_to_eef(
    gz::sim::EntityComponentManager &_ecm,
    gz::sim::Entity& _entity);

  void create_detachable_joint(
    gz::sim::EntityComponentManager &_ecm,
    const gz::sim::Entity& _entity,
    const int index);

  int index{0};

  // Plugin parameters
  double break_threshold_{0.6}; // Force threshold to break the stem (Newtons)
  std::string stem_joint_name_prefix_{"apple_stem_joint_"};
  std::string apple_model_prefix_{"Apple_"};
  std::string stem_link_{"apple_stem_link"};
  std::string tree_model_{"ApplePlant_1"};
  std::string tree_link_{"apple_plant_link"};
  bool scan_for_new_stem_joints_{false}; // Wheter to scan for new joints every tick

  gz::transport::Node::Publisher outputPub_;

  // List of monitored joints entities (stem joints)
  std::vector<gz::sim::Entity> monitored_joints_;
  std::vector<gz::sim::Entity> joints_to_break_;
  std::unordered_map<gz::sim::Entity, gz::sim::Entity> detachable_joints_;
  std::unordered_map<gz::sim::Entity, gz::sim::Entity> child_detachable_joints_;
  gz::sim::Entity attached_joint_;
  bool attached{false};
  int count{0};

};

}  // namespace mobi_plugins

#endif  // MOBI_PLUGINS__STEM_BREAK_PLUGIN_HH_