/**
 * mycobot_csv.hpp — Layer 1 refactor of strict mirror.
 *
 * L1 changes:
 *   - C #define macros for CiA 402 bits → C++ constexpr constants
 *   - Constants scoped inside the namespace (no global pollution)
 *   - Magic numbers from .cpp lifted into named timing constants here
 *
 * What did NOT change:
 *   - PDO struct memory layout (still packed, same field order)
 *   - Numeric values of any constant
 *   - Class shape, method signatures, member variables
 *
 * Verification at this layer: compile, run hardware test 3.2 + 3.3.
 * Behavior must be indistinguishable from L0.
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
/* PDO structures — byte-for-byte identical to simple_ng.c (verbatim) */
/* ================================================================== */
typedef struct __attribute__((packed)) {
    uint16_t controlword;
    int32_t  target_velocity;   /* 0x60FF:00  Target Velocity 32-bit */
    uint16_t touch_probe_func;
    uint32_t physical_output;
} csv_rxpdo_t;  /* 12 bytes */

typedef struct __attribute__((packed)) {
    uint16_t statusword;
    int32_t  position_actual;
    int16_t  torque_actual;
    int32_t  following_error;
    uint16_t touch_probe_stat;
    int32_t  touch_probe_pos1;
    int32_t  touch_probe_pos2;
    uint32_t physical_inputs;
} csv_txpdo_t;  /* 26 bytes */

/* ================================================================== */
/* CiA 402 controlword bit positions                                  */
/* (was: #define CW_SWITCH_ON (1<<0), etc.)                           */
/* ================================================================== */
namespace cw {
    constexpr uint16_t SWITCH_ON         = 1u << 0;
    constexpr uint16_t ENABLE_VOLTAGE    = 1u << 1;
    constexpr uint16_t QUICK_STOP        = 1u << 2;
    constexpr uint16_t ENABLE_OPERATION  = 1u << 3;
    constexpr uint16_t FAULT_RESET       = 1u << 7;

    /* Standard composed controlwords for the CiA 402 state machine */
    constexpr uint16_t SHUTDOWN          = QUICK_STOP | ENABLE_VOLTAGE;                                       /* 0x06 */
    constexpr uint16_t SWITCH_ON_CMD     = QUICK_STOP | ENABLE_VOLTAGE | SWITCH_ON;                           /* 0x07 */
    constexpr uint16_t ENABLE_OP_CMD     = QUICK_STOP | ENABLE_VOLTAGE | SWITCH_ON | ENABLE_OPERATION;        /* 0x0F */
}

/* ================================================================== */
/* CiA 402 statusword patterns                                        */
/* (was: #define SW_READY_TO_SWITCH_ON 0x0021, etc.)                  */
/* ================================================================== */
namespace sw {
    constexpr uint16_t READY_TO_SWITCH_ON = 0x0021;
    constexpr uint16_t SWITCHED_ON        = 0x0023;
    constexpr uint16_t OPERATION_ENABLED  = 0x0027;
    constexpr uint16_t FAULT_BIT          = 0x0008;
    constexpr uint16_t STATE_MASK         = 0x006F;
}

/* ================================================================== */
/* Brake control (physical_output bit 0 maps to brake relay DO1)      */
/* ================================================================== */
namespace brake {
    constexpr uint32_t RELEASED = 0x00000001u;
    constexpr uint32_t ENGAGED  = 0x00000000u;
}

/* ================================================================== */
/* Timing constants — was bare integers in the .cpp body              */
/* All durations in microseconds unless noted.                        */
/* ================================================================== */
namespace timing {
    /* Sleeps used while polling for a state transition or settle. */
    constexpr int POLL_CYCLE_US        =   5'000;   /* 5 ms — matches drive interpolation period */
    constexpr int MODE_SETTLE_US       =  50'000;   /* 50 ms — wait after writing mode (0x6060)  */
    constexpr int ERROR_ACK_SETTLE_US  = 100'000;   /* 100 ms — after acking a slave error      */
    constexpr int DRIVE_DISABLE_US     =  50'000;   /* 50 ms — between disable steps             */

    /* Retry budgets (number of POLL_CYCLE_US iterations).
       Effective wall-time = count × POLL_CYCLE_US.                */
    constexpr int FAULT_RESET_RETRIES        = 100;   /* 500 ms total */
    constexpr int CIA402_TRANSITION_RETRIES  = 200;   /* 1   s  total */
    constexpr int BRAKE_RELEASE_CYCLES       =  20;   /* 100 ms total */

    /* EtherCAT bring-up retries (one per ecx_statecheck call). */
    constexpr int SAFE_OP_RETRIES   = 20;
    constexpr int OPERATIONAL_RETRIES = 40;

    /* PDO priming counts before requesting OPERATIONAL.
       Sum (15) matches simple_ng.c (5 at line 385 + 10 at line 401). */
    constexpr int PRIMING_INITIAL_CYCLES = 5;
    constexpr int PRIMING_FINAL_CYCLES   = 10;

    /* PDO roundtrip wait budget */
    constexpr int RECEIVE_TIMEOUT_US = 10'000;
}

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
  /* ros2_control buffers (SI units) */
  std::vector<double> hw_positions_;
  std::vector<double> hw_velocities_;
  std::vector<double> hw_velocity_commands_;

  /* per-joint hardware mapping */
  std::vector<int>     joint_to_slave_;
  std::vector<double>  counts_per_rad_;
  std::vector<int32_t> last_position_counts_;

  /* plugin-level config */
  std::string ifname_;
  size_t      n_joints_{0};

  /* SOEM state */
  ecx_contextt context_;
  uint8_t      io_map_[4096]{};
  uint8_t      group_{0};
  bool         soem_running_{false};

  /* convenience pointers into the IO map */
  std::vector<csv_rxpdo_t *> rxpdo_;
  std::vector<csv_txpdo_t *> txpdo_;

  rclcpp::Logger logger_{rclcpp::get_logger("MyCobotCSV")};

  /* helpers */
  bool init_soem();
  bool reach_safe_op();
  bool reach_operational();
  bool enable_drive(int slave_idx);
  void disable_drive(int slave_idx);
  void close_soem();
  int  fieldbus_roundtrip();

  static const char * cia402_state_str(uint16_t status);
  static int slave_csv_config(ecx_contextt * context, uint16_t slave);
};

}  // namespace mycobot_csv
