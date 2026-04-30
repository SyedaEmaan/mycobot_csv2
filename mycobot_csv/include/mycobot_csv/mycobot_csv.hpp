/**
 * mycobot_csv.hpp — Layer 3 refactor.
 *
 * L3 changes:
 *   - New `BringupResult` enum class for typed error returns from helpers
 *   - Helper signatures changed: bool → BringupResult
 *   - `result_str(BringupResult)` for log-friendly conversion
 *
 * What did NOT change:
 *   - PDO struct layouts
 *   - All constants in cw::, sw::, brake::, timing:: namespaces
 *   - Public ros2_control SystemInterface methods
 *
 * The helpers are private, so the API surface visible to ros2_control
 * is unchanged. Only the internal contract between on_activate() and
 * its helpers is more typed.
 */

#pragma once

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include <vector>
#include <string>
#include <cstdint>

extern "C" {
#include "soem/soem.h"
}

namespace mycobot_csv {

/* ================================================================== */
/* PDO structures — verbatim from simple_ng.c                         */
/* ================================================================== */
typedef struct __attribute__((packed)) {
    uint16_t controlword;
    int32_t  target_velocity;
    uint16_t touch_probe_func;
    uint32_t physical_output;
} csv_rxpdo_t;

typedef struct __attribute__((packed)) {
    uint16_t statusword;
    int32_t  position_actual;
    int16_t  torque_actual;
    int32_t  following_error;
    uint16_t touch_probe_stat;
    int32_t  touch_probe_pos1;
    int32_t  touch_probe_pos2;
    uint32_t physical_inputs;
} csv_txpdo_t;

/* ================================================================== */
/* CiA 402 controlword bits & composed values                         */
/* ================================================================== */
namespace cw {
    constexpr uint16_t SWITCH_ON         = 1u << 0;
    constexpr uint16_t ENABLE_VOLTAGE    = 1u << 1;
    constexpr uint16_t QUICK_STOP        = 1u << 2;
    constexpr uint16_t ENABLE_OPERATION  = 1u << 3;
    constexpr uint16_t FAULT_RESET       = 1u << 7;

    constexpr uint16_t SHUTDOWN          = QUICK_STOP | ENABLE_VOLTAGE;
    constexpr uint16_t SWITCH_ON_CMD     = QUICK_STOP | ENABLE_VOLTAGE | SWITCH_ON;
    constexpr uint16_t ENABLE_OP_CMD     = QUICK_STOP | ENABLE_VOLTAGE | SWITCH_ON | ENABLE_OPERATION;
}

/* ================================================================== */
/* CiA 402 statusword patterns                                        */
/* ================================================================== */
namespace sw {
    constexpr uint16_t READY_TO_SWITCH_ON = 0x0021;
    constexpr uint16_t SWITCHED_ON        = 0x0023;
    constexpr uint16_t OPERATION_ENABLED  = 0x0027;
    constexpr uint16_t FAULT_BIT          = 0x0008;
    constexpr uint16_t STATE_MASK         = 0x006F;
}

/* ================================================================== */
/* Brake control                                                      */
/* ================================================================== */
namespace brake {
    constexpr uint32_t RELEASED = 0x00000001u;
    constexpr uint32_t ENGAGED  = 0x00000000u;
}

/* ================================================================== */
/* Timing constants                                                   */
/* ================================================================== */
namespace timing {
    constexpr int POLL_CYCLE_US        =   5'000;
    constexpr int MODE_SETTLE_US       =  50'000;
    constexpr int ERROR_ACK_SETTLE_US  = 100'000;
    constexpr int DRIVE_DISABLE_US     =  50'000;

    constexpr int FAULT_RESET_RETRIES        = 100;
    constexpr int CIA402_TRANSITION_RETRIES  = 200;
    constexpr int BRAKE_RELEASE_CYCLES       =  20;

    constexpr int SAFE_OP_RETRIES   = 20;
    constexpr int OPERATIONAL_RETRIES = 40;

    constexpr int PRIMING_INITIAL_CYCLES = 5;
    constexpr int PRIMING_FINAL_CYCLES   = 10;

    constexpr int RECEIVE_TIMEOUT_US = 10'000;
}

/* ================================================================== */
/* L3: typed result for bring-up helpers                              */
/*                                                                     */
/* Each helper that previously returned bool now returns this enum.    */
/* OK = success; everything else is a specific failure mode.           */
/* on_activate() switches on the value to log a meaningful reason.     */
/* ================================================================== */
enum class BringupResult {
    OK,

    /* init_soem failures */
    EC_INIT_FAILED,           /* ec_init() returned 0 — interface or perms */
    NO_SLAVES_FOUND,          /* ec_config_init() returned 0 — no slaves   */
    INVALID_SLAVE_INDEX,      /* URDF slave_index outside discovered bus   */
    PDO_SIZE_MISMATCH,        /* mapped bytes ≠ struct size — config bug   */
    NULL_PDO_BUFFER,          /* slavelist[s].outputs/inputs is null       */

    /* reach_safe_op / reach_operational failures */
    SAFE_OP_TIMEOUT,          /* did not reach EC_STATE_SAFE_OP            */
    OPERATIONAL_TIMEOUT,      /* did not reach EC_STATE_OPERATIONAL        */

    /* enable_drive failures */
    FAULT_NOT_CLEARED,        /* fault did not clear during reset retries  */
    SHUTDOWN_FAILED,          /* CW=0x06 did not yield READY_TO_SWITCH_ON  */
    SWITCH_ON_FAILED,         /* CW=0x07 did not yield SWITCHED_ON         */
    ENABLE_OPERATION_FAILED,  /* CW=0x0F did not yield OPERATION_ENABLED   */
};

const char * result_str(BringupResult r);

/* ================================================================== */
/* Plugin class                                                        */
/* ================================================================== */
class MyCobotCSV : public hardware_interface::SystemInterface
{
public:
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  /* ros2_control buffers */
  std::vector<double> hw_positions_;
  std::vector<double> hw_velocities_;
  std::vector<double> hw_velocity_commands_;

  std::vector<int>     joint_to_slave_;
  std::vector<double>  counts_per_rad_;
  std::vector<int32_t> last_position_counts_;

  std::string ifname_;
  size_t      n_joints_{0};

  /* SOEM state */
  ecx_contextt context_;
  uint8_t      io_map_[4096]{};
  uint8_t      group_{0};
  bool         soem_running_{false};

  std::vector<csv_rxpdo_t *> rxpdo_;
  std::vector<csv_txpdo_t *> txpdo_;

  rclcpp::Logger logger_{rclcpp::get_logger("MyCobotCSV")};

  /* helpers — L3 changed return types from bool to BringupResult */
  BringupResult init_soem();
  BringupResult reach_safe_op();
  BringupResult reach_operational();
  BringupResult enable_drive(int slave_idx);

  void disable_drive(int slave_idx);
  void close_soem();
  int  fieldbus_roundtrip();

  static const char * cia402_state_str(uint16_t status);
  static int slave_csv_config(ecx_contextt * context, uint16_t slave);
};

}  // namespace mycobot_csv
