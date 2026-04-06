#include "stem_break_plugin/stem_break_plugin.hh"

namespace mobi_plugins
{

StemBreakPlugin::StemBreakPlugin()
{}

void StemBreakPlugin::Configure(const gz::sim::Entity &_entity,
  const std::shared_ptr<const sdf::Element> &_sdf,
  gz::sim::EntityComponentManager &_ecm,
  gz::sim::EventManager &_eventMgr)
{
  if (_sdf->HasElement("break_threshold")) {
    break_threshold_ = _sdf->Get<double>("break_threshold");
  }
  if (_sdf->HasElement("stem_joint_name_prefix")) {
    stem_joint_name_prefix_ = _sdf->Get<std::string>("stem_joint_name_prefix");
  }
  if (_sdf->HasElement("scan_for_new_stem_joints")) {
    scan_for_new_stem_joints_ = _sdf->Get<bool>("scan_for_new_stem_joints");
  }
  if (_sdf->HasElement("apple_model_prefix")) {
    apple_model_prefix_ = _sdf->Get<std::string>("apple_model_prefix");
  }
  if (_sdf->HasElement("stem_link")) {
    stem_link_ = _sdf->Get<std::string>("stem_link");
  }
  if (_sdf->HasElement("tree_model")) {
    tree_model_ = _sdf->Get<std::string>("tree_model");
  }
  if (_sdf->HasElement("tree_link")) {
    tree_link_ = _sdf->Get<std::string>("tree_link");
  }

}

void StemBreakPlugin::scan_stem_joints(gz::sim::EntityComponentManager &_ecm)
{
  // Only look for joints
  _ecm.Each<gz::sim::components::Name, gz::sim::components::Joint>(
    [this](const gz::sim::Entity &_entity,
      const gz::sim::components::Name * _name,
      const gz::sim::components::Joint *) -> bool
    {
      const std::string& joint_name = _name->Data();

      // Skip joint if it does not match the prefix
      if (joint_name.find(stem_joint_name_prefix_) == std::string::npos) {
        return true;
      }

      auto is_monitored = std::find(
        monitored_joints_.begin(),
        monitored_joints_.end(),
        _entity);

      if (is_monitored == monitored_joints_.end()) {
        std::cout << "JointName: " << joint_name << std::endl;
        monitored_joints_.push_back(_entity);
      }

      return true;
    }
  );

}

void StemBreakPlugin::create_detachable_joint(
  gz::sim::EntityComponentManager &_ecm,
  const gz::sim::Entity& _entity,
  const int index)
{
  auto childModelEntity = _ecm.EntityByComponents(
    gz::sim::components::Model(),
    gz::sim::components::Name(apple_model_prefix_+std::to_string(index)));

  auto parentModelEntity = _ecm.EntityByComponents(
    gz::sim::components::Model(),
    gz::sim::components::Name(tree_model_));

  auto parentLinkEntity = _ecm.EntityByComponents(
    gz::sim::components::Link(), gz::sim::components::ParentEntity(parentModelEntity),
    gz::sim::components::Name(tree_link_));

  auto childLinkEntity = _ecm.EntityByComponents(
    gz::sim::components::Link(), gz::sim::components::ParentEntity(childModelEntity),
    gz::sim::components::Name(stem_link_));

  auto detachableJointEntity = _ecm.CreateEntity();

  _ecm.CreateComponent(
    detachableJointEntity,
    gz::sim::components::DetachableJoint({parentLinkEntity, childLinkEntity, "fixed"}));
  _ecm.CreateComponent(
    detachableJointEntity,
    gz::sim::components::Name("tree_stem_joint_"+std::to_string(index)));
  std::atomic<bool> attachRequested{true};
  std::atomic<bool> isAttached{true};
  gz::msgs::StringMsg detachedStateMsg;
  detachedStateMsg.set_data("attached");

  outputPub_.Publish(detachedStateMsg);

  detachable_joints_[_entity] = detachableJointEntity;
  child_detachable_joints_[_entity] = childLinkEntity;

  // _ecm.RequestRemoveEntity(detachableJointEntity, true);
}

void StemBreakPlugin::attach_detach_to_eef(
  gz::sim::EntityComponentManager &_ecm,
  gz::sim::Entity& _entity)
{
  auto parentLinkEntity = _ecm.EntityByComponents(
    gz::sim::components::Link(),
    gz::sim::components::Name("arm_end_effector_link"));

  auto detachableJointEntity = _ecm.CreateEntity();

  _ecm.CreateComponent(
    detachableJointEntity,
    gz::sim::components::DetachableJoint({parentLinkEntity, _entity, "fixed"}));
  std::atomic<bool> attachRequested{true};
  std::atomic<bool> isAttached{true};
  gz::msgs::StringMsg detachedStateMsg;
  detachedStateMsg.set_data("attached");

  outputPub_.Publish(detachedStateMsg);

  attached_joint_ = detachableJointEntity;

  // _ecm.RequestRemoveEntity(detachableJointEntity, true);
}

void StemBreakPlugin::PreUpdate(const gz::sim::UpdateInfo &_info,
  gz::sim::EntityComponentManager &_ecm)
{
  if (scan_for_new_stem_joints_) {
    scan_stem_joints(_ecm);
  }

  if (attached && (count % 100000)) {
    _ecm.RequestRemoveEntity(attached_joint_, true);
    attached = false;
  }

  index = 0;

  for (auto jointEntity: monitored_joints_) {
    if (!_ecm.Component<gz::sim::components::JointTransmittedWrench>(jointEntity)) {
      _ecm.CreateComponent(jointEntity, gz::sim::components::JointTransmittedWrench());
      std::cout << "[StemBreakPlugin] Enabled wrench on joint entity: "
            << jointEntity << std::endl;
    }
    if (!detachable_joints_[jointEntity]) {
      std::cout << "[StemBreakPlugin] Created detachable joint entity: tree_stem_joint_"
            << index << std::endl;
      create_detachable_joint(_ecm, jointEntity, index);
    }
    ++index;
  }

  for (auto jointToBreak: joints_to_break_) {
    auto *nameComp = _ecm.Component<gz::sim::components::Name>(jointToBreak);
    if (nameComp)
    {
      std::cout << "[StemBreakPlugin] Breaking joint: "
            << nameComp->Data() << std::endl;
    }

    _ecm.RequestRemoveEntity(jointToBreak, true);

    if (!attached) {
      attach_detach_to_eef(_ecm, child_detachable_joints_[jointToBreak]);
      attached = true;
    }

    _ecm.RequestRemoveEntity(detachable_joints_[jointToBreak], true);

    monitored_joints_.erase(
      std::remove(monitored_joints_.begin(),
                  monitored_joints_.end(), jointToBreak),
      monitored_joints_.end());
  }

  joints_to_break_.clear();
  ++count;

}

void StemBreakPlugin::PostUpdate(const gz::sim::UpdateInfo &_info,
  const gz::sim::EntityComponentManager &_ecm)
{
  for (auto JointEntity: monitored_joints_) {
    auto* wrench = _ecm.Component<gz::sim::components::JointTransmittedWrench>(JointEntity);

    if (!wrench) {
      continue;
    }

    const auto &force = wrench->Data().force();
    double magnitude = std::sqrt(
      force.x() * force.x() +
      force.y() * force.y() +
      force.z() * force.z());

    if (magnitude > this->break_threshold_)
    {
      std::cout << "Force: "<< magnitude << std::endl;
      joints_to_break_.push_back(JointEntity);
    }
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