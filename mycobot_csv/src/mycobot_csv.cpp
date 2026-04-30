/**
 * mycobot_csv.cpp — Layer 3 refactor.
 *
 * L3 changes (this file):
 *   - Helper functions return BringupResult enum instead of bool
 *   - Specific failure modes captured in enum value (no more "false")
 *   - on_activate() switches on the result and logs the failure reason
 *   - result_str() converts enum to log-friendly string
 *
 * Control flow is identical to L2. Every place that used to "return false"
 * now "returns BringupResult::SOMETHING_SPECIFIC", and every place that
 * used to "return true" now "returns BringupResult::OK". The conditions
 * under which each return fires are unchanged.
 *
 * No SDO writes, PDO content, controlword values, or timing changed.
 */

#include "mycobot_csv/mycobot_csv.hpp"
#include "pluginlib/class_list_macros.hpp"

#include <cmath>
#include <cstring>
#include <limits>

namespace mycobot_csv {

/* ============================================================================
 * L3: BringupResult → string for logging
 * ========================================================================== */
const char * result_str(BringupResult r)
{
    switch (r) {
        case BringupResult::OK:                       return "OK";
        case BringupResult::EC_INIT_FAILED:           return "EC_INIT_FAILED";
        case BringupResult::NO_SLAVES_FOUND:          return "NO_SLAVES_FOUND";
        case BringupResult::INVALID_SLAVE_INDEX:      return "INVALID_SLAVE_INDEX";
        case BringupResult::PDO_SIZE_MISMATCH:        return "PDO_SIZE_MISMATCH";
        case BringupResult::NULL_PDO_BUFFER:          return "NULL_PDO_BUFFER";
        case BringupResult::SAFE_OP_TIMEOUT:          return "SAFE_OP_TIMEOUT";
        case BringupResult::OPERATIONAL_TIMEOUT:      return "OPERATIONAL_TIMEOUT";
        case BringupResult::FAULT_NOT_CLEARED:        return "FAULT_NOT_CLEARED";
        case BringupResult::SHUTDOWN_FAILED:          return "SHUTDOWN_FAILED";
        case BringupResult::SWITCH_ON_FAILED:         return "SWITCH_ON_FAILED";
        case BringupResult::ENABLE_OPERATION_FAILED:  return "ENABLE_OPERATION_FAILED";
    }
    return "UNKNOWN";
}

/* ============================================================================
 * === simple_ng.c:53-67  cia402_state_str (verbatim) ===
 * ========================================================================== */
const char * MyCobotCSV::cia402_state_str(uint16_t status)
{
    uint16_t masked = status & sw::STATE_MASK;
    if ((masked & 0x004F) == 0x0040)               return "NOT_READY_TO_SWITCH_ON";
    if ((masked & 0x006F) == 0x0060)               return "SWITCH_ON_DISABLED";
    if ((masked & 0x006F) == sw::READY_TO_SWITCH_ON) return "READY_TO_SWITCH_ON";
    if ((masked & 0x006F) == sw::SWITCHED_ON)        return "SWITCHED_ON";
    if ((masked & 0x006F) == sw::OPERATION_ENABLED)  return "OPERATION_ENABLED";
    if ((masked & 0x006F) == 0x0007)               return "QUICK_STOP_ACTIVE";
    if ((masked & 0x004F) == 0x000F)               return "FAULT_REACTION_ACTIVE";
    if ((masked & 0x006F) == 0x0028)               return "FAULT";
    if (status & sw::FAULT_BIT)                    return "FAULT";
    return "UNKNOWN";
}

/* ============================================================================
 * === simple_ng.c:107-254  laifual_csv_config ===
 * Note: this function returns int (1/-1) because that's SOEM's PO2SOconfig
 * callback contract. Cannot be changed without forking SOEM.
 * ========================================================================== */
int MyCobotCSV::slave_csv_config(ecx_contextt * context, uint16_t slave)
{
    int wc;
    uint8_t zero = 0;

    int8_t mode = 9;
    wc = ecx_SDOwrite(context, slave, 0x6060, 0x00, FALSE,
                      sizeof(mode), &mode, EC_TIMEOUTSAFE);
    if (wc <= 0) return -1;
    osal_usleep(timing::MODE_SETTLE_US);

    int8_t mode_rb = 0;
    int sz = sizeof(mode_rb);
    ecx_SDOread(context, slave, 0x6060, 0x00, FALSE, &sz, &mode_rb, EC_TIMEOUTSAFE);
    if (mode_rb != 9) return -1;

    int8_t interp_val = 5;
    int8_t interp_idx = -3;
    ecx_SDOwrite(context, slave, 0x60C2, 0x01, FALSE,
                 sizeof(interp_val), &interp_val, EC_TIMEOUTSAFE);
    ecx_SDOwrite(context, slave, 0x60C2, 0x02, FALSE,
                 sizeof(interp_idx), &interp_idx, EC_TIMEOUTSAFE);

    uint32_t tx_objs[] = {
        0x60410010, 0x60640020, 0x60770010, 0x60F40020,
        0x60B90010, 0x60BA0020, 0x60BC0020, 0x60FD0020
    };
    const int tx_count = 8;

    ecx_SDOwrite(context, slave, 0x1A02, 0x00, FALSE,
                 sizeof(zero), &zero, EC_TIMEOUTSAFE);
    for (int i = 0; i < tx_count; i++) {
        wc = ecx_SDOwrite(context, slave, 0x1A02, i + 1, FALSE,
                          sizeof(tx_objs[i]), &tx_objs[i], EC_TIMEOUTSAFE);
        if (wc <= 0) return -1;
    }
    uint8_t eight = 8;
    ecx_SDOwrite(context, slave, 0x1A02, 0x00, FALSE,
                 sizeof(eight), &eight, EC_TIMEOUTSAFE);

    uint32_t rx_objs[] = {
        0x60400010, 0x60FF0020, 0x60B80010, 0x60FE0120
    };
    const int rx_count = 4;

    ecx_SDOwrite(context, slave, 0x1602, 0x00, FALSE,
                 sizeof(zero), &zero, EC_TIMEOUTSAFE);
    for (int i = 0; i < rx_count; i++) {
        wc = ecx_SDOwrite(context, slave, 0x1602, i + 1, FALSE,
                          sizeof(rx_objs[i]), &rx_objs[i], EC_TIMEOUTSAFE);
        if (wc <= 0) return -1;
    }
    uint8_t four = 4;
    ecx_SDOwrite(context, slave, 0x1602, 0x00, FALSE,
                 sizeof(four), &four, EC_TIMEOUTSAFE);

    uint32_t output_mask = brake::RELEASED;
    ecx_SDOwrite(context, slave, 0x60FE, 0x02, FALSE,
                 sizeof(output_mask), &output_mask, EC_TIMEOUTSAFE);

    uint16_t rx_map = 0x1602;
    uint16_t tx_map = 0x1A02;
    uint8_t  one    = 1;

    ecx_SDOwrite(context, slave, 0x1C12, 0x00, FALSE, sizeof(zero), &zero, EC_TIMEOUTSAFE);
    ecx_SDOwrite(context, slave, 0x1C12, 0x01, FALSE, sizeof(rx_map), &rx_map, EC_TIMEOUTSAFE);
    ecx_SDOwrite(context, slave, 0x1C12, 0x00, FALSE, sizeof(one), &one, EC_TIMEOUTSAFE);

    ecx_SDOwrite(context, slave, 0x1C13, 0x00, FALSE, sizeof(zero), &zero, EC_TIMEOUTSAFE);
    ecx_SDOwrite(context, slave, 0x1C13, 0x01, FALSE, sizeof(tx_map), &tx_map, EC_TIMEOUTSAFE);
    ecx_SDOwrite(context, slave, 0x1C13, 0x00, FALSE, sizeof(one), &one, EC_TIMEOUTSAFE);

    uint16_t sync_free = 0;
    ecx_SDOwrite(context, slave, 0x1C32, 0x01, FALSE,
                 sizeof(sync_free), &sync_free, EC_TIMEOUTSAFE);
    ecx_SDOwrite(context, slave, 0x1C33, 0x01, FALSE,
                 sizeof(sync_free), &sync_free, EC_TIMEOUTSAFE);

    return 1;
}

int MyCobotCSV::fieldbus_roundtrip()
{
    ecx_send_processdata(&context_);
    return ecx_receive_processdata(&context_, timing::RECEIVE_TIMEOUT_US);
}

/* ============================================================================
 * === simple_ng.c:257-380  init_soem ===
 * ========================================================================== */
BringupResult MyCobotCSV::init_soem()
{
    std::memset(&context_, 0, sizeof(context_));
    std::memset(io_map_, 0, sizeof(io_map_));

    RCLCPP_INFO(logger_, "EtherCAT bring-up: ec_init on '%s'", ifname_.c_str());
    if (!ecx_init(&context_, ifname_.c_str())) {
        RCLCPP_ERROR(logger_,
            "ec_init failed on '%s'. Check interface name and CAP_NET_RAW.",
            ifname_.c_str());
        return BringupResult::EC_INIT_FAILED;
    }

    if (ecx_config_init(&context_) <= 0) {
        RCLCPP_ERROR(logger_, "No EtherCAT slaves found on '%s'.", ifname_.c_str());
        ecx_close(&context_);
        return BringupResult::NO_SLAVES_FOUND;
    }
    RCLCPP_INFO(logger_, "EtherCAT: %d slave(s) discovered.", context_.slavecount);

    for (size_t i = 0; i < n_joints_; ++i) {
        int s = joint_to_slave_[i];
        if (s < 1 || s > context_.slavecount) {
            RCLCPP_ERROR(logger_,
                "Joint '%s' references slave %d but bus has %d slaves.",
                info_.joints[i].name.c_str(), s, context_.slavecount);
            ecx_close(&context_);
            return BringupResult::INVALID_SLAVE_INDEX;
        }
        context_.slavelist[s].PO2SOconfig = &MyCobotCSV::slave_csv_config;
        RCLCPP_DEBUG(logger_, "Attached PO2SOconfig hook to slave %d (joint '%s').",
                     s, info_.joints[i].name.c_str());
    }

    ecx_config_map_group(&context_, io_map_, group_);

    for (size_t i = 0; i < n_joints_; ++i) {
        int s = joint_to_slave_[i];
        uint16_t wd_off = 0;
        ecx_FPWR(&context_.port, context_.slavelist[s].configadr,
                 0x0422, sizeof(wd_off), &wd_off, EC_TIMEOUTRET);
    }

    ec_groupt * grp = context_.grouplist + group_;
    if (grp->Obytes != sizeof(csv_rxpdo_t)) {
        RCLCPP_ERROR(logger_,
            "Output PDO size mismatch: mapped %d bytes, expected %zu (csv_rxpdo_t). "
            "Did slave_csv_config() succeed on every slave?",
            grp->Obytes, sizeof(csv_rxpdo_t));
        ecx_close(&context_);
        return BringupResult::PDO_SIZE_MISMATCH;
    }
    if (grp->Ibytes != sizeof(csv_txpdo_t)) {
        RCLCPP_ERROR(logger_,
            "Input PDO size mismatch: mapped %d bytes, expected %zu (csv_txpdo_t). "
            "Did slave_csv_config() succeed on every slave?",
            grp->Ibytes, sizeof(csv_txpdo_t));
        ecx_close(&context_);
        return BringupResult::PDO_SIZE_MISMATCH;
    }
    RCLCPP_DEBUG(logger_, "PDO sizes verified: out=%zu bytes, in=%zu bytes.",
                 sizeof(csv_rxpdo_t), sizeof(csv_txpdo_t));

    for (size_t i = 0; i < n_joints_; ++i) {
        int s = joint_to_slave_[i];
        rxpdo_[s] = reinterpret_cast<csv_rxpdo_t *>(context_.slavelist[s].outputs);
        txpdo_[s] = reinterpret_cast<csv_txpdo_t *>(context_.slavelist[s].inputs);
        if (!rxpdo_[s] || !txpdo_[s]) {
            RCLCPP_ERROR(logger_, "Slave %d: null PDO buffer after mapping.", s);
            ecx_close(&context_);
            return BringupResult::NULL_PDO_BUFFER;
        }
    }

    return BringupResult::OK;
}

BringupResult MyCobotCSV::reach_safe_op()
{
    context_.slavelist[0].state = EC_STATE_SAFE_OP;
    ecx_writestate(&context_, 0);

    for (int retries = 0; retries < timing::SAFE_OP_RETRIES; ++retries) {
        ecx_statecheck(&context_, 0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE);
        ecx_readstate(&context_);
        if (context_.slavelist[0].state >= EC_STATE_SAFE_OP) {
            RCLCPP_DEBUG(logger_, "SAFE_OP reached after %d retries.", retries);
            return BringupResult::OK;
        }
        for (int s = 1; s <= context_.slavecount; ++s) {
            if (context_.slavelist[s].state == (EC_STATE_SAFE_OP + EC_STATE_ERROR) ||
                context_.slavelist[s].state == (EC_STATE_PRE_OP  + EC_STATE_ERROR)) {
                RCLCPP_WARN(logger_,
                    "Slave %d in error state during SAFE_OP transition (state=0x%02X), acknowledging.",
                    s, context_.slavelist[s].state);
                context_.slavelist[s].state =
                    (context_.slavelist[s].state & 0x0F) + EC_STATE_ACK;
                ecx_writestate(&context_, s);
                osal_usleep(timing::ERROR_ACK_SETTLE_US);
            }
        }
    }
    return (context_.slavelist[0].state >= EC_STATE_SAFE_OP)
         ? BringupResult::OK
         : BringupResult::SAFE_OP_TIMEOUT;
}

BringupResult MyCobotCSV::reach_operational()
{
    for (size_t i = 0; i < n_joints_; ++i) {
        int s = joint_to_slave_[i];
        rxpdo_[s]->controlword      = cw::SHUTDOWN;
        rxpdo_[s]->target_velocity  = 0;
        rxpdo_[s]->touch_probe_func = 0;
        rxpdo_[s]->physical_output  = brake::ENGAGED;
    }
    for (int i = 0; i < timing::PRIMING_INITIAL_CYCLES; ++i) fieldbus_roundtrip();
    for (int i = 0; i < timing::PRIMING_FINAL_CYCLES;   ++i) fieldbus_roundtrip();
    RCLCPP_DEBUG(logger_, "PDO buffer primed (%d initial + %d final cycles).",
                 timing::PRIMING_INITIAL_CYCLES, timing::PRIMING_FINAL_CYCLES);

    context_.slavelist[0].state = EC_STATE_OPERATIONAL;
    ecx_writestate(&context_, 0);

    for (int retries = 0; retries < timing::OPERATIONAL_RETRIES; ++retries) {
        fieldbus_roundtrip();
        ecx_statecheck(&context_, 0, EC_STATE_OPERATIONAL, EC_TIMEOUTSTATE / 10);
        ecx_readstate(&context_);
        bool all_op = true;
        for (size_t j = 0; j < n_joints_; ++j) {
            if (context_.slavelist[joint_to_slave_[j]].state != EC_STATE_OPERATIONAL) {
                all_op = false;
                break;
            }
        }
        if (all_op) {
            RCLCPP_DEBUG(logger_, "OPERATIONAL reached after %d retries.", retries);
            return BringupResult::OK;
        }
    }
    return BringupResult::OPERATIONAL_TIMEOUT;
}

/* ============================================================================
 * === simple_ng.c:446-517  cia402_enable ===
 * ========================================================================== */
BringupResult MyCobotCSV::enable_drive(int s)
{
    uint16_t status;
    int retries;

    fieldbus_roundtrip();
    status = txpdo_[s]->statusword;
    RCLCPP_DEBUG(logger_, "Slave %d enable entry: sw=0x%04X (%s)",
                 s, status, cia402_state_str(status));

    /* Fault reset */
    if (status & sw::FAULT_BIT) {
        RCLCPP_WARN(logger_, "Slave %d entered enable() in FAULT state (sw=0x%04X), resetting.",
                    s, status);
        rxpdo_[s]->controlword = cw::FAULT_RESET;
        for (retries = 0; retries < timing::FAULT_RESET_RETRIES; ++retries) {
            fieldbus_roundtrip();
            status = txpdo_[s]->statusword;
            if (!(status & sw::FAULT_BIT)) break;
            osal_usleep(timing::POLL_CYCLE_US);
        }
        if (status & sw::FAULT_BIT) {
            RCLCPP_ERROR(logger_,
                "Slave %d: fault did not clear after %d retries (sw=0x%04X). Check drive's error register (0x603F).",
                s, timing::FAULT_RESET_RETRIES, status);
            return BringupResult::FAULT_NOT_CLEARED;
        }
    }

    /* Shutdown → READY_TO_SWITCH_ON */
    rxpdo_[s]->controlword = cw::SHUTDOWN;
    for (retries = 0; retries < timing::CIA402_TRANSITION_RETRIES; ++retries) {
        fieldbus_roundtrip();
        status = txpdo_[s]->statusword;
        if ((status & sw::STATE_MASK) == sw::READY_TO_SWITCH_ON) break;
        osal_usleep(timing::POLL_CYCLE_US);
    }
    if ((status & sw::STATE_MASK) != sw::READY_TO_SWITCH_ON) {
        RCLCPP_ERROR(logger_,
            "Slave %d: failed Shutdown after %d/%d retries. sw=0x%04X (%s)",
            s, retries, timing::CIA402_TRANSITION_RETRIES, status, cia402_state_str(status));
        return BringupResult::SHUTDOWN_FAILED;
    }
    RCLCPP_DEBUG(logger_, "Slave %d: Shutdown OK after %d retries.", s, retries);

    /* Switch On → SWITCHED_ON */
    rxpdo_[s]->controlword = cw::SWITCH_ON_CMD;
    for (retries = 0; retries < timing::CIA402_TRANSITION_RETRIES; ++retries) {
        fieldbus_roundtrip();
        status = txpdo_[s]->statusword;
        if ((status & sw::STATE_MASK) == sw::SWITCHED_ON) break;
        osal_usleep(timing::POLL_CYCLE_US);
    }
    if ((status & sw::STATE_MASK) != sw::SWITCHED_ON) {
        RCLCPP_ERROR(logger_,
            "Slave %d: failed Switch On after %d/%d retries. sw=0x%04X (%s)",
            s, retries, timing::CIA402_TRANSITION_RETRIES, status, cia402_state_str(status));
        return BringupResult::SWITCH_ON_FAILED;
    }
    RCLCPP_DEBUG(logger_, "Slave %d: Switch On OK after %d retries.", s, retries);

    /* Enable Operation → OPERATION_ENABLED */
    rxpdo_[s]->controlword = cw::ENABLE_OP_CMD;
    for (retries = 0; retries < timing::CIA402_TRANSITION_RETRIES; ++retries) {
        fieldbus_roundtrip();
        status = txpdo_[s]->statusword;
        if ((status & sw::STATE_MASK) == sw::OPERATION_ENABLED) break;
        osal_usleep(timing::POLL_CYCLE_US);
    }
    if ((status & sw::STATE_MASK) != sw::OPERATION_ENABLED) {
        RCLCPP_ERROR(logger_,
            "Slave %d: failed Enable Operation after %d/%d retries. sw=0x%04X (%s)",
            s, retries, timing::CIA402_TRANSITION_RETRIES, status, cia402_state_str(status));
        return BringupResult::ENABLE_OPERATION_FAILED;
    }
    RCLCPP_DEBUG(logger_, "Slave %d: Enable Operation OK after %d retries.", s, retries);

    /* Brake release */
    for (int i = 0; i < timing::BRAKE_RELEASE_CYCLES; ++i) {
        rxpdo_[s]->controlword     = cw::ENABLE_OP_CMD;
        rxpdo_[s]->target_velocity = 0;
        rxpdo_[s]->physical_output = brake::RELEASED;
        fieldbus_roundtrip();
        osal_usleep(timing::POLL_CYCLE_US);
    }

    RCLCPP_INFO(logger_,
        "Slave %d: OPERATION_ENABLED, brake released. position_actual=%d counts.",
        s, txpdo_[s]->position_actual);
    return BringupResult::OK;
}

void MyCobotCSV::disable_drive(int s)
{
    if (!txpdo_[s] || !rxpdo_[s]) return;

    RCLCPP_DEBUG(logger_, "Slave %d: disable_drive() entry (sw=0x%04X / %s)",
                 s, txpdo_[s]->statusword, cia402_state_str(txpdo_[s]->statusword));

    rxpdo_[s]->target_velocity = 0;
    rxpdo_[s]->controlword     = cw::ENABLE_OP_CMD;
    rxpdo_[s]->physical_output = brake::RELEASED;
    fieldbus_roundtrip();
    osal_usleep(timing::DRIVE_DISABLE_US);

    rxpdo_[s]->physical_output = brake::ENGAGED;
    rxpdo_[s]->controlword     = cw::SHUTDOWN;
    fieldbus_roundtrip();
    fieldbus_roundtrip();
    osal_usleep(timing::DRIVE_DISABLE_US);

    RCLCPP_INFO(logger_, "Slave %d: disabled, brake engaged.", s);
}

void MyCobotCSV::close_soem()
{
    if (!soem_running_) return;
    context_.slavelist[0].state = EC_STATE_INIT;
    ecx_writestate(&context_, 0);
    ecx_close(&context_);
    soem_running_ = false;
    RCLCPP_INFO(logger_, "EtherCAT socket closed.");
}

/* ============================================================================
 * ros2_control SystemInterface lifecycle methods
 * ========================================================================== */
hardware_interface::CallbackReturn MyCobotCSV::on_init(
    const hardware_interface::HardwareInfo & info)
{
    if (hardware_interface::SystemInterface::on_init(info) !=
        hardware_interface::CallbackReturn::SUCCESS) {
        return hardware_interface::CallbackReturn::ERROR;
    }

    auto it = info_.hardware_parameters.find("ifname");
    if (it == info_.hardware_parameters.end()) {
        RCLCPP_ERROR(logger_, "Missing required <param name=\"ifname\"> in URDF.");
        return hardware_interface::CallbackReturn::ERROR;
    }
    ifname_ = it->second;

    n_joints_ = info_.joints.size();
    hw_positions_.assign(n_joints_, 0.0);
    hw_velocities_.assign(n_joints_, 0.0);
    hw_velocity_commands_.assign(n_joints_, std::numeric_limits<double>::quiet_NaN());
    joint_to_slave_.assign(n_joints_, 0);
    counts_per_rad_.assign(n_joints_, 0.0);
    last_position_counts_.assign(n_joints_, 0);

    int max_slave = 0;
    for (size_t i = 0; i < n_joints_; ++i) {
        const auto & j = info_.joints[i];

        auto it_s = j.parameters.find("slave_index");
        auto it_c = j.parameters.find("counts_per_rad");
        if (it_s == j.parameters.end() || it_c == j.parameters.end()) {
            RCLCPP_ERROR(logger_,
                "Joint '%s' is missing required <param>: slave_index AND counts_per_rad",
                j.name.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }
        joint_to_slave_[i] = std::stoi(it_s->second);
        counts_per_rad_[i] = std::stod(it_c->second);
        if (joint_to_slave_[i] > max_slave) max_slave = joint_to_slave_[i];

        bool has_vel_cmd = false;
        for (const auto & ci : j.command_interfaces) {
            if (ci.name == hardware_interface::HW_IF_VELOCITY) has_vel_cmd = true;
        }
        if (!has_vel_cmd) {
            RCLCPP_ERROR(logger_,
                "Joint '%s' must declare a 'velocity' command interface (CSV mode).",
                j.name.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }

        RCLCPP_DEBUG(logger_, "Joint '%s' configured: slave=%d, counts_per_rad=%.1f",
                     j.name.c_str(), joint_to_slave_[i], counts_per_rad_[i]);
    }

    rxpdo_.assign(max_slave + 1, nullptr);
    txpdo_.assign(max_slave + 1, nullptr);

    RCLCPP_DEBUG(logger_,
        "MyCobotCSV initialised: ifname='%s', %zu joint(s), max slave %d.",
        ifname_.c_str(), n_joints_, max_slave);

    return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface>
MyCobotCSV::export_state_interfaces()
{
    std::vector<hardware_interface::StateInterface> ifaces;
    for (size_t i = 0; i < n_joints_; ++i) {
        ifaces.emplace_back(info_.joints[i].name,
                            hardware_interface::HW_IF_POSITION, &hw_positions_[i]);
        ifaces.emplace_back(info_.joints[i].name,
                            hardware_interface::HW_IF_VELOCITY, &hw_velocities_[i]);
    }
    return ifaces;
}

std::vector<hardware_interface::CommandInterface>
MyCobotCSV::export_command_interfaces()
{
    std::vector<hardware_interface::CommandInterface> ifaces;
    for (size_t i = 0; i < n_joints_; ++i) {
        ifaces.emplace_back(info_.joints[i].name,
                            hardware_interface::HW_IF_VELOCITY,
                            &hw_velocity_commands_[i]);
    }
    return ifaces;
}

hardware_interface::CallbackReturn MyCobotCSV::on_activate(
    const rclcpp_lifecycle::State & /*previous_state*/)
{
    RCLCPP_INFO(logger_, "Activating MyCobotCSV (%zu joint(s) on '%s')...",
                n_joints_, ifname_.c_str());

    if (auto r = init_soem(); r != BringupResult::OK) {
        RCLCPP_ERROR(logger_, "Activation failed in init_soem(): %s", result_str(r));
        return hardware_interface::CallbackReturn::ERROR;
    }
    soem_running_ = true;

    if (auto r = reach_safe_op(); r != BringupResult::OK) {
        RCLCPP_ERROR(logger_, "Activation failed reaching SAFE_OP: %s", result_str(r));
        close_soem();
        return hardware_interface::CallbackReturn::ERROR;
    }

    if (auto r = reach_operational(); r != BringupResult::OK) {
        RCLCPP_ERROR(logger_, "Activation failed reaching OPERATIONAL: %s", result_str(r));
        close_soem();
        return hardware_interface::CallbackReturn::ERROR;
    }

    for (size_t i = 0; i < n_joints_; ++i) {
        int s = joint_to_slave_[i];
        if (auto r = enable_drive(s); r != BringupResult::OK) {
            RCLCPP_ERROR(logger_,
                "Drive enable failed for joint '%s' (slave %d): %s",
                info_.joints[i].name.c_str(), s, result_str(r));
            close_soem();
            return hardware_interface::CallbackReturn::ERROR;
        }
    }

    for (size_t i = 0; i < n_joints_; ++i) {
        int s = joint_to_slave_[i];
        int32_t cnt = txpdo_[s]->position_actual;
        last_position_counts_[i]  = cnt;
        hw_positions_[i]          = static_cast<double>(cnt) / counts_per_rad_[i];
        hw_velocities_[i]         = 0.0;
        hw_velocity_commands_[i]  = 0.0;
    }

    RCLCPP_INFO(logger_, "MyCobotCSV ACTIVE — %zu drive(s) operating in CSV mode.",
                n_joints_);
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn MyCobotCSV::on_deactivate(
    const rclcpp_lifecycle::State & /*previous_state*/)
{
    RCLCPP_INFO(logger_, "Deactivating MyCobotCSV...");
    for (size_t i = 0; i < n_joints_; ++i) {
        disable_drive(joint_to_slave_[i]);
    }
    close_soem();
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type MyCobotCSV::read(
    const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
    const double dt = period.seconds() > 1e-6 ? period.seconds() : 0.005;

    for (size_t i = 0; i < n_joints_; ++i) {
        int s = joint_to_slave_[i];
        int32_t cnt = txpdo_[s]->position_actual;

        hw_positions_[i]  = static_cast<double>(cnt) / counts_per_rad_[i];
        hw_velocities_[i] =
            (static_cast<double>(cnt - last_position_counts_[i]) / counts_per_rad_[i]) / dt;
        last_position_counts_[i] = cnt;
    }

    static rclcpp::Clock dbg_clock(RCL_STEADY_TIME);
    if (n_joints_ > 0) {
        RCLCPP_DEBUG_THROTTLE(logger_, dbg_clock, 500,
            "j0 pos=%.4f rad vel=%.4f rad/s cnt=%d",
            hw_positions_[0], hw_velocities_[0], last_position_counts_[0]);
    }
    return hardware_interface::return_type::OK;
}

hardware_interface::return_type MyCobotCSV::write(
    const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
    for (size_t i = 0; i < n_joints_; ++i) {
        int s = joint_to_slave_[i];

        double cmd_rad_per_sec = hw_velocity_commands_[i];
        if (!std::isfinite(cmd_rad_per_sec)) cmd_rad_per_sec = 0.0;

        int32_t cnt_per_sec = static_cast<int32_t>(
            std::lround(cmd_rad_per_sec * counts_per_rad_[i]));

        rxpdo_[s]->target_velocity  = cnt_per_sec;
        rxpdo_[s]->controlword      = cw::ENABLE_OP_CMD;
        rxpdo_[s]->physical_output  = brake::RELEASED;
        rxpdo_[s]->touch_probe_func = 0;
    }

    int wkc = fieldbus_roundtrip();
    if (wkc <= 0) {
        static rclcpp::Clock throttle_clock(RCL_STEADY_TIME);
        RCLCPP_WARN_THROTTLE(logger_, throttle_clock, 1000,
            "PDO roundtrip wkc=%d (link issue or slave dropped from OP).", wkc);
    }
    return hardware_interface::return_type::OK;
}

}  // namespace mycobot_csv

PLUGINLIB_EXPORT_CLASS(mycobot_csv::MyCobotCSV,
                       hardware_interface::SystemInterface)
