#include "stem_break_plugin/stem_break_plugin.hh"

#include "stem_break_plugin/grasp_utils.hh"

namespace mobi_plugins
{

StemBreakPlugin::StemBreakPlugin()
{
  gzmsg << "[StemBreakPlugin] Loaded." << std::endl;
}

void StemBreakPlugin::Configure(const gz::sim::Entity& /*_entity*/,
  const std::shared_ptr<const sdf::Element>& _sdf,
  gz::sim::EntityComponentManager& _ecm,
  gz::sim::EventManager& /*_eventMgr*/)
{
  (void) _ecm;
  if (_sdf->HasElement("break_force_threshold")) {
    break_force_threshold_ = _sdf->Get<double>("break_force_threshold");
  }
  if (_sdf->HasElement("break_persistence_ticks")) {
    break_persistence_ticks_ = _sdf->Get<int>("break_persistence_ticks");
  }
  if (_sdf->HasElement("scan_for_new_stem_joints")) {
    scan_for_new_stem_joints_ = _sdf->Get<bool>("scan_for_new_stem_joints");
  }
  if (_sdf->HasElement("fruit_model_name_prefix")) {
    fruit_model_name_prefix_ = _sdf->Get<std::string>("fruit_model_name_prefix");
  }
  if (_sdf->HasElement("stem_joint_name")) {
    stem_joint_name_ = _sdf->Get<std::string>("stem_joint_name");
  }
  if (_sdf->HasElement("stem_link_name")) {
    stem_link_name_ = _sdf->Get<std::string>("stem_link_name");
  }
  if (_sdf->HasElement("tree_model_name")) {
    tree_model_name_ = _sdf->Get<std::string>("tree_model_name");
  }
  if (_sdf->HasElement("tree_link_name")) {
    tree_link_name_ = _sdf->Get<std::string>("tree_link_name");
  }
  if (_sdf->HasElement("eef_link_name")) {
    eef_link_name_ = _sdf->Get<std::string>("eef_link_name");
  }
}

void StemBreakPlugin::PreUpdate(const gz::sim::UpdateInfo& /*_info*/,
  gz::sim::EntityComponentManager& _ecm)
{
  if (count < 1) {
    scan_stem_joints(_ecm);
  } else if (scan_for_new_stem_joints_ && !count%1000) {
    scan_stem_joints(_ecm);
  }

  if (joint_to_break_copy_ != gz::sim::kNullEntity) {
    const auto *nameComp = _ecm.Component<gz::sim::components::Name>(joint_to_break_);
    gzdbg << "[StemBreakPlugin] Breaking joint: "
          << nameComp->Data() << std::endl;

    // Remove monitored and detachable joints from ecm
    // _ecm.RequestRemoveEntity(joint_to_break_, true);
    _ecm.RequestRemoveEntity(detachable_joint_by_stem_joint_[joint_to_break_], true);

    std::cout << "Det Joint removed" << std::endl;

    eef_attachment_joint_entity_ = _ecm.CreateEntity();
    grasp_utils::attach_to_eef(
      outputPub_, _ecm,
      eef_attachment_joint_entity_, eef_link_name_,
      fruit_link_by_stem_joint_[joint_to_break_]);

    std::cout << "EEF Joint added" << std::endl;

    // Clear remove entities from memory
    monitored_joints_.erase(
      std::remove(monitored_joints_.begin(),
                  monitored_joints_.end(), joint_to_break_),
                  monitored_joints_.end());
    detachable_joint_by_stem_joint_.erase(joint_to_break_);
    joint_to_break_copy_ = gz::sim::kNullEntity;
  }

  if (attached_) {
    double magnitude = grasp_utils::get_force_magnitude(_ecm, joint_to_break_);

    gzdbg << "Attached force: "<< magnitude << std::endl;

    if (magnitude < 2) {
      ++tick;
      if (tick > 25) {
        gzmsg << "Detaching object ..." << std::endl;
        grasp_utils::detach_from_eef(_ecm, eef_attachment_joint_entity_);
        attached_ = false;
        tick = 0;
        joint_to_break_ = gz::sim::kNullEntity;
        gzmsg << "Object detached." << std::endl;
      }
    } else {
      tick = 0;
    }
  }
}

void StemBreakPlugin::PostUpdate(const gz::sim::UpdateInfo& /*_info*/,
  const gz::sim::EntityComponentManager &_ecm)
{
  if (count < 1000) {
    ++count;
    return;
  }

  if (attached_) {
    return;
  }

  int total = monitored_joints_.size();
  int current_joint = 0;

  // Only works for one joint at the moment
  // TODO: Implement a multi-joint force checker
  for (auto monitored_joint: monitored_joints_) {
    ++current_joint;
    double magnitude = grasp_utils::get_force_magnitude(_ecm, monitored_joint);

    if (magnitude > break_force_threshold_)
    {
      gzdbg << "Tick: " << tick << ", Force: "<< magnitude << std::endl;
      if (tick < break_persistence_ticks_) {
        ++tick;
        return;
      }
      // Reset tick after adding the joint to break
      std::cout << "Threshold broken." << std::endl;
      joint_to_break_ = monitored_joint;
      joint_to_break_copy_ = joint_to_break_;
      attached_ = true;
      tick = 0;
    }
    // Reset tick counter if no joint exceeded threshold in this cycle
    if (current_joint == total) {
      tick = 0;
    }
  }
}

void StemBreakPlugin::scan_stem_joints(gz::sim::EntityComponentManager& ecm)
{
  // Only look for joints
  ecm.Each<gz::sim::components::Name, gz::sim::components::Joint>(
    [this](const gz::sim::Entity& _entity,
      const gz::sim::components::Name* _name,
      const gz::sim::components::Joint*) -> bool
    {
      const std::string& joint_name = _name->Data();

      // Skip joint if it does not match the name
      if (joint_name.find(stem_joint_name_) == std::string::npos) {
        return true;
      }

      // Avoid duplicate registration
      auto is_monitored = std::find(
        monitored_joints_.begin(),
        monitored_joints_.end(),
        _entity);

      if (is_monitored == monitored_joints_.end()) {
        gzdbg << "Joint Found: " << joint_name << std::endl;
        monitored_joints_.push_back(_entity);
      }

      return true;
    }
  );

  // Initializes Wrench and Detachable Joint for each monitored joint
  int index = 0;
  for (auto monitored_joint: monitored_joints_) {
    enable_wrench_if_not_enabled(ecm, monitored_joint, index);
    if (!detachable_joint_by_stem_joint_[monitored_joint]) {
      create_tree_fruit_detachable_joint(ecm, monitored_joint, index);
    }
    ++index;
  }
}

void StemBreakPlugin::create_tree_fruit_detachable_joint(
  gz::sim::EntityComponentManager& ecm,
  const gz::sim::Entity& joint_entity,
  const int index)
{
  tree_stem_joint_name_ = "tree_stem_joint_" + std::to_string(index);

  auto childModelEntity = ecm.EntityByComponents(
    gz::sim::components::Model(),
    gz::sim::components::Name(fruit_model_name_prefix_+std::to_string(index)));

  auto parentModelEntity = ecm.EntityByComponents(
    gz::sim::components::Model(),
    gz::sim::components::Name(tree_model_name_));

  auto parentLinkEntity = ecm.EntityByComponents(
    gz::sim::components::Link(), gz::sim::components::ParentEntity(parentModelEntity),
    gz::sim::components::Name(tree_link_name_));

  auto childLinkEntity = ecm.EntityByComponents(
    gz::sim::components::Link(), gz::sim::components::ParentEntity(childModelEntity),
    gz::sim::components::Name(stem_link_name_));

  auto detachableJointEntity = ecm.CreateEntity();

  ecm.CreateComponent(
    detachableJointEntity,
    gz::sim::components::DetachableJoint({parentLinkEntity, childLinkEntity, "fixed"}));
  ecm.CreateComponent(
    detachableJointEntity,
    gz::sim::components::Name("tree_stem_joint_"+std::to_string(index)));
  gz::msgs::StringMsg detachedStateMsg;
  detachedStateMsg.set_data("attached");

  outputPub_.Publish(detachedStateMsg);

  detachable_joint_by_stem_joint_[joint_entity] = detachableJointEntity;
  fruit_link_by_stem_joint_[joint_entity] = childLinkEntity;

  gzdbg << "[StemBreakPlugin] Created detachable joint entity: "
        << tree_stem_joint_name_ << std::endl;
}

void StemBreakPlugin::enable_wrench_if_not_enabled(
  gz::sim::EntityComponentManager& ecm,
  const gz::sim::Entity& joint_entity,
  const int index)
{
  if (!ecm.Component<gz::sim::components::JointTransmittedWrench>(joint_entity)) {
    ecm.CreateComponent(joint_entity, gz::sim::components::JointTransmittedWrench());

    gzdbg << "[StemBreakPlugin] Enabled wrench on joint "
          << joint_entity << " for " << fruit_model_name_prefix_ << index << std::endl;
  }
}

}  // namespace mobi_plugins

#include <gz/plugin/Register.hh>

GZ_ADD_PLUGIN(mobi_plugins::StemBreakPlugin,
              gz::sim::System,
              mobi_plugins::StemBreakPlugin::ISystemConfigure,
              mobi_plugins::StemBreakPlugin::ISystemPreUpdate,
              mobi_plugins::StemBreakPlugin::ISystemPostUpdate)
GZ_ADD_PLUGIN_ALIAS(mobi_plugins::StemBreakPlugin,
                    "mobi_plugins::StemBreakPlugin")