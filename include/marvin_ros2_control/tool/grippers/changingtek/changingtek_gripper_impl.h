#pragma once

#include "marvin_ros2_control/tool/grippers/changingtek/changingtek_gripper.h"
#include "MarvinSDK.h"
#include <thread>
#include <chrono>
#include <cstdio>
#include <algorithm>
#include "rclcpp/logging.hpp"
#include "gripper_hardware_common/utils/PositionConverter.h"
#include "gripper_hardware_common/utils/TorqueConverter.h"
#include "gripper_hardware_common/utils/VelocityConverter.h"

namespace marvin_ros2_control
{
    template<typename Config>
    ChangingtekGripper<Config>::ChangingtekGripper(Clear485Func clear_485, Send485Func send_485,
                                                   GetChDataFunc on_get_ch_data)
        : ModbusGripper(clear_485, send_485, on_get_ch_data),
          acceleration_set_(false), deceleration_set_(false),
          cached_velocity_reg_(0xFFFF), cached_torque_reg_(0xFFFF)
    {
    }

    template<typename Config>
    bool ChangingtekGripper<Config>::initialize()
    {
        bool result = writeSingleRegister(Config::SLAVE_ID, Config::INIT_REG_ADDR, Config::POWER_ON,
                                        Config::WRITE_SINGLE_FUNCTION);
        RCLCPP_INFO(logger_, "Initializing Changingtek Gripper (slave: 0x%02X)", Config::SLAVE_ID);
        RCLCPP_INFO(logger_, "Initializing Changingtek Gripper (%d)", result);
        return result;
    }

    template<typename Config>
    bool ChangingtekGripper<Config>::move_gripper(double normalized_torque, double normalized_velocity, double normalized_pos)
    {
        using namespace gripper_hardware_common;

        const uint16_t modbus_pos = PositionConverter::Changingtek::normalizedToModbus(
            normalized_pos, Config::MAX_POSITION_MM);
        const int modbus_torque = TorqueConverter::Changingtek::normalizedToModbus(
            normalized_torque, Config::MAX_TORQUE_VALUE);
        const int vel_byte = VelocityConverter::Changingtek::normalizedToVelocityRegister(
            normalized_velocity, Config::MAX_VELOCITY_VALUE);
        int position = static_cast<int>(modbus_pos);
        uint16_t vel_value = static_cast<uint16_t>(vel_byte);
        
        RCLCPP_INFO(logger_, "Changingtek Gripper - pos: %.3f->%d, vel_norm: %.3f->%u, trq_norm: %.3f->%d",
                   normalized_pos, position, normalized_velocity, vel_value, normalized_torque, modbus_torque);
        
        uint16_t trq_value = static_cast<uint16_t>(modbus_torque & 0xFFFF);
        target_position_reg_ = static_cast<uint16_t>(position & 0xFFFF);
        target_velocity_reg_ = vel_value;
        target_torque_reg_ = trq_value;

        pending_position_write_ = true;
        if (!acceleration_set_)
        {
            pending_accel_write_ = true;
        }
        if (!deceleration_set_)
        {
            pending_decel_write_ = true;
        }
        if (vel_value != cached_velocity_reg_)
        {
            pending_velocity_write_ = true;
        }
        if (trq_value != cached_torque_reg_)
        {
            pending_torque_write_ = true;
        }
        pending_trigger_write_ = true;

        return advanceCommCycle();
    }

    template<typename Config>
    bool ChangingtekGripper<Config>::advanceCommCycle()
    {
        if (pending_position_write_)
        {
            const std::vector<uint16_t> position_values = {0x0000, target_position_reg_};
            const bool ok = writeMultipleRegisters(Config::SLAVE_ID, Config::POS_REG_ADDR, position_values,
                                                   Config::WRITE_FUNCTION);
            if (ok)
            {
                pending_position_write_ = false;
            }
            return ok;
        }
        if (pending_accel_write_)
        {
            const bool ok = sendWriteSingleRegisterAsync(Config::SLAVE_ID, Config::ACCELERATION_REG,
                                                         Config::DEFAULT_ACCELERATION, Config::WRITE_SINGLE_FUNCTION);
            if (ok)
            {
                pending_accel_write_ = false;
                acceleration_set_ = true;
            }
            return ok;
        }
        if (pending_decel_write_)
        {
            const bool ok = sendWriteSingleRegisterAsync(Config::SLAVE_ID, Config::DECELERATION_REG,
                                                         Config::DEFAULT_DECELERATION, Config::WRITE_SINGLE_FUNCTION);
            if (ok)
            {
                pending_decel_write_ = false;
                deceleration_set_ = true;
            }
            return ok;
        }
        if (pending_velocity_write_)
        {
            const bool ok = sendWriteSingleRegisterAsync(Config::SLAVE_ID, Config::VELOCITY_REG,
                                                         target_velocity_reg_, Config::WRITE_SINGLE_FUNCTION);
            if (ok)
            {
                pending_velocity_write_ = false;
                cached_velocity_reg_ = target_velocity_reg_;
            }
            return ok;
        }
        if (pending_torque_write_)
        {
            const bool ok = sendWriteSingleRegisterAsync(Config::SLAVE_ID, Config::TORQUE_REG,
                                                         target_torque_reg_, Config::WRITE_SINGLE_FUNCTION);
            if (ok)
            {
                pending_torque_write_ = false;
                cached_torque_reg_ = target_torque_reg_;
            }
            return ok;
        }
        if (pending_trigger_write_)
        {
            const bool ok = sendWriteSingleRegisterAsync(Config::SLAVE_ID, Config::TRIGGER_REG_ADDR,
                                                         Config::TRIGGER_VALUE, Config::WRITE_SINGLE_FUNCTION);
            if (ok)
            {
                pending_trigger_write_ = false;
            }
            return ok;
        }
        return sendReadRequestAsync(Config::SLAVE_ID, Config::FEEDBACK_REG_ADDR, 2, Config::READ_FUNCTION);
    }

    template<typename Config>
    bool ChangingtekGripper<Config>::getStatus()
    {
        return advanceCommCycle();
    }

    template<typename Config>
    void ChangingtekGripper<Config>::updateStatusFromResponse(const std::vector<uint16_t>& registers)
    {
        if (registers.size() >= 2)
        {
            // Parse position: (high << 16) + low
            uint32_t modbus_pos = (static_cast<uint32_t>(registers[0]) << 16) | registers[1];
            cached_position_ = gripper_hardware_common::PositionConverter::Changingtek::modbusToNormalized(
                modbus_pos, Config::MAX_POSITION_MM);
            cached_velocity_ = 0;
            cached_torque_ = 0;
            status_valid_ = true;
        }
    }

    template<typename Config>
    bool ChangingtekGripper<Config>::processReadResponse(const uint8_t* data, size_t data_size,
                                                         int& torque, int& velocity, double& position)
    {
        // Parse Modbus response
        std::vector<uint16_t> registers = ModbusIO::parseModbusResponse(data, data_size, Config::SLAVE_ID, Config::READ_FUNCTION);
        if (registers.size() < 2)
        {
            // Response too short or parse failed: need at least 2 registers (4 bytes) for position
            std::string hex;
            for (size_t i = 0; i < data_size && i < 32; ++i)
            {
                char buf[4];
                snprintf(buf, sizeof(buf), " %02X", data[i]);
                hex += buf;
            }
            RCLCPP_DEBUG(logger_, "Changingtek processReadResponse: got %zu registers (need 2), data_size=%zu, first bytes:%s",
                         registers.size(), data_size, hex.c_str());
            return false;
        }

        // 32-bit position: manufacturer SDK uses (high << 16) | low; support both [high,low] and [low,high] word order
        uint32_t raw = (static_cast<uint32_t>(registers[0]) << 16) | registers[1];
        if (raw & 0x80000000u)
            raw -= 0x100000000u;  // 32-bit signed per manufacturer
        int32_t modbus_pos_signed = static_cast<int32_t>(raw);
        uint32_t modbus_pos = static_cast<uint32_t>(modbus_pos_signed < 0 ? 0 : modbus_pos_signed);
        // If value exceeds range, try opposite word order (some devices send [low, high])
        if (modbus_pos > Config::MAX_POSITION_MM && registers.size() >= 2)
        {
            raw = (static_cast<uint32_t>(registers[1]) << 16) | registers[0];
            if (raw & 0x80000000u)
                raw -= 0x100000000u;
            modbus_pos_signed = static_cast<int32_t>(raw);
            modbus_pos = static_cast<uint32_t>(modbus_pos_signed < 0 ? 0 : (modbus_pos_signed > static_cast<int32_t>(Config::MAX_POSITION_MM) ? Config::MAX_POSITION_MM : modbus_pos_signed));
        }
        if (modbus_pos > Config::MAX_POSITION_MM)
            modbus_pos = Config::MAX_POSITION_MM;

        position = gripper_hardware_common::PositionConverter::Changingtek::modbusToNormalized(
            modbus_pos, Config::MAX_POSITION_MM);
        velocity = 0;
        torque = 0;
        cached_position_ = position;
        status_valid_ = true;
        RCLCPP_DEBUG(logger_, "Changingtek processReadResponse: regs [0x%04X 0x%04X] -> modbus_pos=%u -> normalized=%.4f",
                     registers[0], registers[1], modbus_pos, position);
        return true;
    }

    template<typename Config>
    void ChangingtekGripper<Config>::deinitialize()
    {
        resetState();
        RCLCPP_INFO(logger_, "Changingtek Gripper deinitialized");
    }

    template<typename Config>
    void ChangingtekGripper<Config>::resetState()
    {
        acceleration_set_ = false;
        deceleration_set_ = false;
        cached_velocity_reg_ = 0xFFFF;
        cached_torque_reg_ = 0xFFFF;
        pending_position_write_ = false;
        pending_accel_write_ = false;
        pending_decel_write_ = false;
        pending_velocity_write_ = false;
        pending_torque_write_ = false;
        pending_trigger_write_ = false;
        status_valid_ = false;
    }
} // namespace marvin_ros2_control
