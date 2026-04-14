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

/**
 * @class mobi_plugins::StemBreakPlugin
 *
 * @brief GZ Plugin that simulates fruit stem breakage by force threshold.
 */
class StemBreakPlugin :
  public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate,
  public gz::sim::ISystemPostUpdate
{
public:
  /**
   * @brief A constructor for mobi_plugins::StemBreakPlugin class.
   */
  explicit StemBreakPlugin();

  /**
   * @brief A destructor for mobi_plugins::StemBreakPlugin class.
   */
  ~StemBreakPlugin() override = default;

  /**
   * @brief Configure the system
   *
   * Reads SDF parameters.
   * @param _sdf The SDF Element associated with this system plugin.
   * @param _ecm The EntityComponentManager of the given simulation instance.
   */
  void Configure(const gz::sim::Entity& /*_entity*/,
    const std::shared_ptr<const sdf::Element>& _sdf,
    gz::sim::EntityComponentManager& _ecm,
    gz::sim::EventManager& /*_eventMgr*/) override;

  /**
   * @brief Removes the stem joint + detachable joint, then attach fruit to end effector.
   *
   * @param _ecm The EntityComponentManager of the given simulation instance.
   */
  void PreUpdate(const gz::sim::UpdateInfo& /*_info*/,
    gz::sim::EntityComponentManager& _ecm) override;

  /**
   * @brief Evaluates forces on monitored joints and signals break decisions.
   *
   * @param _ecm The EntityComponentManager of the given simulation instance.
   */
  void PostUpdate(const gz::sim::UpdateInfo& /*_info*/,
    const gz::sim::EntityComponentManager& _ecm) override;

private:
  /**
   * @brief Discovers all stem joints matching the configured name pattern.
   *
   * @param ecm The EntityComponentManager of the given simulation instance.
   */
  void scan_stem_joints(gz::sim::EntityComponentManager& ecm);

  /**
   * @brief Ensures JointTransmittedWrench component is enabled on a joint.
   *
   * @param ecm The EntityComponentManager of the given simulation instance.
   * @param joint_entity The joint entity to enable wrench on.
   * @param index Fruit/joint index.
   */
  void enable_wrench_if_not_enabled(
    gz::sim::EntityComponentManager& ecm,
    const gz::sim::Entity& joint_entity,
    const int index);

  /**
   * @brief Create a detachable joint object to fix the apple stem to the tree.
   *
   * @param ecm The EntityComponentManager of the given simulation instance.
   * @param joint_entity The stem joint entity being monitored.
   * @param index Fruit/joint index.
   */
  void create_tree_fruit_detachable_joint(
    gz::sim::EntityComponentManager& ecm,
    const gz::sim::Entity& joint_entity,
    const int index);

  // ===== Configuration Parameters (read from SDF) =====
  double break_force_threshold_{0.6}; // Force threshold to break the stem (Newtons)
  int break_persistence_ticks_{10};
  std::string fruit_model_name_prefix_{"Apple_"};
  std::string stem_joint_name_{"apple_stem_joint"};
  std::string stem_link_name_{"apple_stem_link"};
  std::string tree_model_name_{"ApplePlant_1"};
  std::string tree_link_name_{"apple_plant_link"};
  std::string eef_link_name_{"arm_end_effector_link"};
  bool scan_for_new_stem_joints_{false}; // Wheter to scan for new joints every tick

  gz::transport::Node::Publisher outputPub_;

  // List of monitored joints entities (stem joints)
  std::vector<gz::sim::Entity> monitored_joints_;
  gz::sim::Entity joint_to_break_{gz::sim::kNullEntity};
  gz::sim::Entity joint_to_break_copy_{gz::sim::kNullEntity};
  std::string tree_stem_joint_name_{""};

  // Maps stem joint → detachable tree-fruit joint
  std::unordered_map<gz::sim::Entity, gz::sim::Entity> detachable_joint_by_stem_joint_;

  // Maps stem joint → fruit stem link
  std::unordered_map<gz::sim::Entity, gz::sim::Entity> fruit_link_by_stem_joint_;

  int count{0}; // Warmup counter (skips force checks until count >= 1000)

  int tick{0}; // Debounce counter for break threshold
  bool attached_{false};
  gz::sim::Entity eef_attachment_joint_entity_; // Detachable joint between end effector and fruit

};

}  // namespace mobi_plugins

#endif  // MOBI_PLUGINS__STEM_BREAK_PLUGIN_HH_