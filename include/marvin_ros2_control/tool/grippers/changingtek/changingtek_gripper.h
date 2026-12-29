#pragma once

#include "marvin_ros2_control/tool/grippers/modbus_gripper.h"
#include "gripper_hardware_common/ChangingtekGripper.h"
#include "gripper_hardware_common/utils/ModbusConfig.h"

namespace marvin_ros2_control
{
    /**
     * @brief Template Changingtek Gripper implementation for Marvin robots
     * 
     * Common implementation for all Changingtek Gripper variants.
     * Configuration is specified as a template parameter from ModbusConfig.
     * 
     * @tparam Config Modbus configuration struct (e.g., ModbusConfig::Changingtek90C, ModbusConfig::Changingtek90D)
     */
    template<typename Config>
    class ChangingtekGripper : public ModbusGripper
    {
    public:
        ChangingtekGripper(Clear485Func clear_485, Send485Func send_485,
                           GetChDataFunc on_get_ch_data = nullptr);
        bool initialize() override;
        bool move_gripper(double normalized_torque, double normalized_velocity, double position) override;
        bool getStatus() override;
        void updateStatusFromResponse(const std::vector<uint16_t>& registers) override;
        bool processReadResponse(const uint8_t* data, size_t data_size,
                                int& torque, int& velocity, double& position) override;
        void deinitialize() override;
        void resetState() override;

    private:
        bool advanceCommCycle();
        bool acceleration_set_;
        bool deceleration_set_;
        /** Last values written to VELOCITY_REG / TORQUE_REG; 0xFFFF = not yet written. */
        uint16_t cached_velocity_reg_ = 0xFFFF;
        uint16_t cached_torque_reg_ = 0xFFFF;
        bool pending_position_write_ = false;
        bool pending_accel_write_ = false;
        bool pending_decel_write_ = false;
        bool pending_velocity_write_ = false;
        bool pending_torque_write_ = false;
        bool pending_trigger_write_ = false;
        uint16_t target_position_reg_ = 0;
        uint16_t target_velocity_reg_ = 0;
        uint16_t target_torque_reg_ = 0;
    };

    // Type aliases for specific variants
    using ChangingtekGripper90C = ChangingtekGripper<gripper_hardware_common::ModbusConfig::Changingtek90C>;
    using ChangingtekGripper90D = ChangingtekGripper<gripper_hardware_common::ModbusConfig::Changingtek90D>;
    using ChangingtekGripper120S = ChangingtekGripper<gripper_hardware_common::ModbusConfig::Changingtek120S>;
} // namespace marvin_ros2_control

// Include template implementation
#include "marvin_ros2_control/tool/grippers/changingtek/changingtek_gripper_impl.h"
