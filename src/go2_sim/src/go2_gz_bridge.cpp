#include "go2_sim/go2_gz_bridge.hpp"


#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>    

namespace go2_sim {
    
    void Go2GzBridge::Configure(
        const gz::sim::Entity &_entity,
        const std::shared_ptr<const sdf::Element> &/* _sdf */,
        gz::sim::EntityComponentManager &_ecm,
        gz::sim::EventManager & /*event_mgr*/
    ) {
        
        model_ = gz::sim::Model(_entity);
        if (!model_.Valid(_ecm)) {
            // gz::common::Console::Error("Invalid model entity\n");
            gzerr << "[go2_gz_bridge] must be attached to a model\n";
            return;
        }
        gzmsg << "[go2_gz_bridge] hello from " << model_.Name(_ecm) << "\n";

    }

    void Go2GzBridge::PreUpdate(
        const gz::sim::UpdateInfo &_info,
        gz::sim::EntityComponentManager &/*_ecm */
    ) {

        if (_info.paused) {
            return ;
        }

        if (_info.iterations % 1000 == 0) {
            gzmsg << "[go2_gz_bridge] PreUpdate step " << _info.iterations << "\n";
        }
    }

} // namespace go2_sim

GZ_ADD_PLUGIN(
    go2_sim::Go2GzBridge,
    gz::sim::System,
    go2_sim::Go2GzBridge::ISystemConfigure,
    go2_sim::Go2GzBridge::ISystemPreUpdate
)