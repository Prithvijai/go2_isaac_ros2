#pragma once

#include <memory>

#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>

namespace go2_sim {

    class Go2GzBridge: public gz::sim::System, public gz::sim::ISystemConfigure, public gz::sim::ISystemPreUpdate  {
        
        public:
            void Configure(
                const gz::sim::Entity &_entity,
                const std::shared_ptr<const sdf::Element> &_sdf,
                gz::sim::EntityComponentManager &_ecm,
                gz::sim::EventManager & event_mgr
            ) override;

            void PreUpdate(
                const gz::sim::UpdateInfo &_info,
                gz::sim::EntityComponentManager &_ecm
            ) override;

        private:
            gz::sim::Model model_{gz::sim::kNullEntity};
    };

} // namespace go2_sim