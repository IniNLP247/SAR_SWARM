#include <mutex>
#include <string>
#include <unordered_set>
#include <vector>

#include <gz/msgs/magnetometer.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Magnetometer.hh>
#include <gz/sim/components/Sensor.hh>
#include <gz/transport/Node.hh>
#include <gz/transport/TopicUtils.hh>

namespace sar_simulation
{
/// Redirects gz-sim8 FLU magnetometer topics (with use_earth_frame_ned=false)
/// and remaps (x, y, z) -> (y, -x, -z) so PX4 GZBridge's (-y, -x, z) produces
/// true right-handed FRD body magnetic field components in Gauss.
class Px4MagFixSystem
  : public gz::sim::System
  , public gz::sim::ISystemPreUpdate
{
public:
  void PreUpdate(
    const gz::sim::UpdateInfo & /*_info*/,
    gz::sim::EntityComponentManager & _ecm) override
  {
    _ecm.Each<gz::sim::components::Magnetometer>(
      [&](const gz::sim::Entity & _entity,
      gz::sim::components::Magnetometer * _magComp) -> bool
      {
        if (this->seenEntities_.count(_entity) > 0) {
          return true;
        }
        this->seenEntities_.insert(_entity);

        std::string origTopic = _magComp->Data().Topic();
        if (origTopic.empty()) {
          if (auto * topicComp = _ecm.Component<gz::sim::components::SensorTopic>(_entity)) {
            origTopic = topicComp->Data();
          }
        }
        if (origTopic.empty()) {
          origTopic = gz::sim::topicFromScopedName(_entity, _ecm, false) + "/magnetometer";
        }
        origTopic = gz::transport::TopicUtils::AsValidTopic(origTopic);
        if (origTopic.empty()) {
          return true;
        }

        const std::string suffix = "_flu";
        if (origTopic.size() >= suffix.size() &&
          origTopic.compare(origTopic.size() - suffix.size(), suffix.size(), suffix) == 0)
        {
          return true;
        }

        const std::string rawTopic = origTopic + suffix;
        _magComp->Data().SetTopic(rawTopic);
        if (auto * topicComp = _ecm.Component<gz::sim::components::SensorTopic>(_entity)) {
          topicComp->Data() = rawTopic;
          _ecm.SetChanged(_entity, gz::sim::components::SensorTopic::typeId,
            gz::sim::ComponentState::OneTimeChange);
        }
        _ecm.SetChanged(_entity, gz::sim::components::Magnetometer::typeId,
          gz::sim::ComponentState::OneTimeChange);

        std::lock_guard<std::mutex> lock(this->mutex_);
        if (this->bridgedTopics_.insert(origTopic).second) {
          auto pub = this->node_.Advertise<gz::msgs::Magnetometer>(origTopic);
          this->publishers_.push_back(pub);
          this->node_.Subscribe<gz::msgs::Magnetometer>(
            rawTopic,
            [pub](const gz::msgs::Magnetometer & _msg) mutable
            {
              gz::msgs::Magnetometer out(_msg);
              out.mutable_field_tesla()->set_x(_msg.field_tesla().y());
              out.mutable_field_tesla()->set_y(-_msg.field_tesla().x());
              out.mutable_field_tesla()->set_z(-_msg.field_tesla().z());
              pub.Publish(out);
            });
        }
        return true;
      });
  }

private:
  gz::transport::Node node_;
  std::mutex mutex_;
  std::unordered_set<gz::sim::Entity> seenEntities_;
  std::unordered_set<std::string> bridgedTopics_;
  std::vector<gz::transport::Node::Publisher> publishers_;
};
}  // namespace sar_simulation

GZ_ADD_PLUGIN(
  sar_simulation::Px4MagFixSystem,
  gz::sim::System,
  sar_simulation::Px4MagFixSystem::ISystemPreUpdate)

GZ_ADD_PLUGIN_ALIAS(
  sar_simulation::Px4MagFixSystem,
  "sar_simulation::Px4MagFixSystem")
