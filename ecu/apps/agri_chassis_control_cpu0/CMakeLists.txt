cmake_minimum_required(VERSION 3.13)

# CPU0 application build switchboard.  The ECU application uses HPM SDK
# middleware directly for RTOS scheduling, Agile Modbus RTU, and CANopenNode;
# protocol code in this repository only contains device-level adapters.
set(CONFIG_FREERTOS 1)
set(CONFIG_AGILE_MODBUS 1)
set(CONFIG_AGILE_MODBUS_RTU 1)
set(CONFIG_CANOPEN 1)

# Default to flash XIP because the MR6750-based ECU boots and is debugged from
# external flash during bench and whole-machine commissioning.
if("${HPM_BUILD_TYPE}" STREQUAL "")
    set(HPM_BUILD_TYPE flash_xip)
endif()

# Keep the project self-contained for developers opening it from SEGGER
# Embedded Studio or CMake without preconfigured SDK environment variables.
if("$ENV{HPM_SDK_BASE}" STREQUAL "")
    set(ENV{HPM_SDK_BASE} "${CMAKE_CURRENT_LIST_DIR}/../../sdk_env_v1.11.0/hpm_sdk")
endif()
if("$ENV{GNURISCV_TOOLCHAIN_PATH}" STREQUAL "")
    set(ENV{GNURISCV_TOOLCHAIN_PATH} "${CMAKE_CURRENT_LIST_DIR}/../../sdk_env_v1.11.0/toolchains/rv32imac_zicsr_zifencei_multilib_b_ext-win")
endif()

find_package(hpm-sdk REQUIRED HINTS $ENV{HPM_SDK_BASE})

project(agri_chassis_control_cpu0)

# Downloadable commissioning image selector.  The default "safe" profile keeps
# the firmware built with no steering PDO output.  The "steer4_remote_90"
# profile is the V10 field-commissioning image for Node5..8 steering only.  The
# "whole_vehicle_motion" profile is the explicit lifted-wheel / field-debug
# image for CAN2 Node1..8 drive + steering RPDO output.  It still leaves
# maintenance SDO writes, drive flash-save and local brake-control paths closed.
set(ECU_COMMISSIONING_PROFILE "safe" CACHE STRING "safe|steer4_remote|steer4_remote_90|whole_vehicle_motion")
set_property(CACHE ECU_COMMISSIONING_PROFILE PROPERTY STRINGS safe steer4_remote steer4_remote_90 whole_vehicle_motion)

# SEGGER emits HPM_SDK_LIB_ITF include directories before app include
# directories.  Put the application source directory at the front of that
# interface so the protected project-local canopen_errno.h is selected before
# the SDK CANopenNode port header, avoiding EMSGSIZE redefinition with the
# toolchain errno.h.
target_include_directories(${HPM_SDK_LIB_ITF} BEFORE INTERFACE "${CMAKE_CURRENT_LIST_DIR}/src")

# Core firmware feature definitions.  CANopenNode is enabled as the only
# CANopen stack; application code talks to it through canopen_master_service and
# servo_drive_canopen instead of hand-built CANopen frames.
#
# CPU0 publishes PDOs to remote drives and observes their TPDO feedback through
# its bus-owned master service.  It has no local RPDO consumers (OD_CNT_RPDO is
# zero), so keep CANopenNode's local receive-PDO implementation out of this
# master build.  Besides saving unused receive filters and processing, this
# prevents the vendor's zero-count RPDO loops from producing SEGGER -Wextra
# type-limit diagnostics.
set(ECU_CANOPEN_MASTER_PDO_CONFIG
    "(CO_CONFIG_TPDO_ENABLE | CO_CONFIG_TPDO_TIMERS_ENABLE | CO_CONFIG_PDO_SYNC_ENABLE | CO_CONFIG_PDO_OD_IO_ACCESS | CO_CONFIG_GLOBAL_RT_FLAG_CALLBACK_PRE | CO_CONFIG_GLOBAL_FLAG_TIMERNEXT | CO_CONFIG_GLOBAL_FLAG_OD_DYNAMIC)")
sdk_compile_definitions(-DUSE_NONVECTOR_MODE=1)
sdk_compile_definitions(-DDISABLE_IRQ_PREEMPTIVE=1)
sdk_compile_definitions(-DECU_ENABLE_CANOPENNODE=1)
sdk_compile_definitions(-DCONFIG_CANOPEN_MASTER=1)
sdk_compile_definitions("-DCO_CONFIG_PDO=${ECU_CANOPEN_MASTER_PDO_CONFIG}")
sdk_compile_definitions("-DCO_CONFIG_FIFO=(CO_CONFIG_FIFO_ENABLE)")
sdk_compile_definitions("-DCO_CONFIG_NMT=0x3002")
sdk_compile_definitions("-DCO_CONFIG_SDO_CLI=(CO_CONFIG_SDO_CLI_ENABLE|CO_CONFIG_SDO_CLI_SEGMENTED)")
# The ECU is a fixed-network master and does not use CANopen TIME or LSS.
# Disabling both saves two HPM6750 hardware RX filters; CAN2 then has room for
# TPDO0, eight exact TPDO1 filters, heartbeat and remote EMCY within the
# controller's immutable 16-filter limit.
sdk_compile_definitions("-DCO_CONFIG_TIME=0")
sdk_compile_definitions("-DCO_CONFIG_LSS=0")
# Both values are optional as a pair.  Use the SDK definition API so a
# commissioning build and its generated SEGGER project have the same speed.
set(ECU_LIFT_SPEED_MM_S "" CACHE STRING "Lift trajectory speed override in mm/s")
set(ECU_LIFT_PROFILE_VELOCITY_RAW "" CACHE STRING "Lift drive profile velocity override")
if(NOT ECU_LIFT_SPEED_MM_S STREQUAL "" OR NOT ECU_LIFT_PROFILE_VELOCITY_RAW STREQUAL "")
    if(NOT ECU_LIFT_SPEED_MM_S MATCHES "^[0-9]+([.][0-9]+)?$" OR
       NOT ECU_LIFT_PROFILE_VELOCITY_RAW MATCHES "^[0-9]+$")
        message(FATAL_ERROR "Set both lift speed overrides to positive numeric values")
    endif()
    if(ECU_LIFT_SPEED_MM_S LESS_EQUAL 0 OR ECU_LIFT_PROFILE_VELOCITY_RAW LESS_EQUAL 0)
        message(FATAL_ERROR "Lift speed overrides must be positive")
    endif()
    sdk_compile_definitions("-DECU_LIFT_INTERPOLATION_SPEED_MM_S=${ECU_LIFT_SPEED_MM_S}")
    sdk_compile_definitions("-DECU_LIFT_PROFILE_VELOCITY_UNITS=${ECU_LIFT_PROFILE_VELOCITY_RAW}")
endif()
sdk_ld_options("-Wl,--wrap=hpm_can_send")
sdk_ld_options("-Wl,--wrap=CO_CANsend")
sdk_ld_options("-lm")

if(ECU_COMMISSIONING_PROFILE STREQUAL "steer4_remote")
    sdk_compile_definitions(-DECU_BUILD_PROFILE_STEER4_REMOTE=1)
    sdk_compile_definitions(-DECU_BUILD_PROFILE_STEER4_REMOTE_90=0)
    sdk_compile_definitions(-DECU_BUILD_PROFILE_WHOLE_VEHICLE_MOTION=0)
    sdk_compile_definitions(-DECU_BUILD_PROFILE_TEXT=\"steer4_remote\")
    sdk_compile_definitions(-DECU_CANOPEN_COMMISSIONING_POLICY=4)
    sdk_compile_definitions(-DECU_COMMISSIONING_STEER_ONLY_MODE=1)
    sdk_compile_definitions(-DECU_ENABLE_MAINTENANCE_SDO_WRITES=0)
    sdk_compile_definitions(-DECU_ENABLE_COMMISSIONING_POWER_DEBUG=0)
    sdk_compile_definitions(-DECU_ENABLE_COMMISSIONING_CANOPEN_SCAN=0)
elseif(ECU_COMMISSIONING_PROFILE STREQUAL "steer4_remote_90")
    sdk_compile_definitions(-DECU_BUILD_PROFILE_STEER4_REMOTE=1)
    sdk_compile_definitions(-DECU_BUILD_PROFILE_STEER4_REMOTE_90=1)
    sdk_compile_definitions(-DECU_BUILD_PROFILE_WHOLE_VEHICLE_MOTION=0)
    sdk_compile_definitions(-DECU_BUILD_PROFILE_TEXT=\"steer4_remote_90\")
    sdk_compile_definitions(-DECU_CANOPEN_COMMISSIONING_POLICY=4)
    sdk_compile_definitions(-DECU_COMMISSIONING_STEER_ONLY_MODE=1)
    sdk_compile_definitions(-DECU_ENABLE_MAINTENANCE_SDO_WRITES=0)
    sdk_compile_definitions(-DECU_ENABLE_COMMISSIONING_POWER_DEBUG=0)
    sdk_compile_definitions(-DECU_ENABLE_COMMISSIONING_CANOPEN_SCAN=0)
elseif(ECU_COMMISSIONING_PROFILE STREQUAL "whole_vehicle_motion")
    sdk_compile_definitions(-DECU_BUILD_PROFILE_STEER4_REMOTE=0)
    sdk_compile_definitions(-DECU_BUILD_PROFILE_STEER4_REMOTE_90=0)
    sdk_compile_definitions(-DECU_BUILD_PROFILE_WHOLE_VEHICLE_MOTION=1)
    sdk_compile_definitions(-DECU_BUILD_PROFILE_TEXT=\"whole_vehicle_motion\")
    sdk_compile_definitions(-DECU_CANOPEN_COMMISSIONING_POLICY=3)
    sdk_compile_definitions(-DECU_COMMISSIONING_STEER_ONLY_MODE=0)
    sdk_compile_definitions(-DECU_ENABLE_MAINTENANCE_SDO_WRITES=0)
    sdk_compile_definitions(-DECU_ENABLE_COMMISSIONING_POWER_DEBUG=0)
    sdk_compile_definitions(-DECU_ENABLE_COMMISSIONING_CANOPEN_SCAN=0)
elseif(ECU_COMMISSIONING_PROFILE STREQUAL "safe")
    sdk_compile_definitions(-DECU_BUILD_PROFILE_STEER4_REMOTE=0)
    sdk_compile_definitions(-DECU_BUILD_PROFILE_STEER4_REMOTE_90=0)
    sdk_compile_definitions(-DECU_BUILD_PROFILE_WHOLE_VEHICLE_MOTION=0)
    sdk_compile_definitions(-DECU_BUILD_PROFILE_TEXT=\"safe\")
else()
    message(FATAL_ERROR "Unsupported ECU_COMMISSIONING_PROFILE='${ECU_COMMISSIONING_PROFILE}'. Use 'safe', 'steer4_remote', 'steer4_remote_90' or 'whole_vehicle_motion'.")
endif()

# CANopenNode is imported vendor middleware. Keep application warnings visible
# while suppressing known vendor unused-parameter diagnostics.
sdk_compile_options("-Wno-unused-parameter")
sdk_ses_compile_options("-Wno-unused-parameter")

# The ECU is commissioned through the MR6750 J-Link/JTAG path.  Keep this
# explicit so a regenerated SEGGER project does not inherit a local Simulator
# session and fail during download/debug startup.
sdk_ses_opt_debug_connection("J-Link")
sdk_ses_opt_debug_jlink_speed(4000)

sdk_inc(src)
sdk_inc(../../common/include)
sdk_inc(../../config/include)
sdk_inc(../../diag/include)
sdk_inc(../../protocol/canopen/od/ds301)
sdk_inc(../../protocol/power_can/include)
sdk_inc(../../protocol/sbus/include)
sdk_inc(../../drivers/adc/include)
sdk_inc(../../drivers/can/include)
sdk_inc(../../drivers/canopen/include)
sdk_inc(../../drivers/dio/include)
sdk_inc(../../drivers/sbus/include)
sdk_inc(../../drivers/status_led/include)
sdk_inc(../../drivers/uart/include)
sdk_inc(../../devices/include)
sdk_inc(../../remote/include)
sdk_inc(../../vehicle/include)
sdk_inc(../../control/include)
sdk_inc(../../ipc/include)
sdk_inc(../../os/include)

sdk_app_src(src/main_cpu0.c)
sdk_app_src(../../config/src/ecu_config.c)
sdk_app_src(../../diag/src/diag_codes.c)
sdk_app_src(../../diag/src/commissioning_debug.c)
sdk_app_src(../../diag/src/runtime_monitor.c)
sdk_app_src(../../protocol/canopen/od/ds301/OD.c)
sdk_app_src(../../drivers/canopen/src/canopen_master_service.c)
sdk_app_src(../../drivers/canopen/src/canopen_pdo_profile.c)
sdk_app_src(../../drivers/canopen/src/hpm_can_send_nonblocking_wrap.c)
sdk_app_src(../../protocol/power_can/src/power_can_protocol.c)
sdk_app_src(../../protocol/sbus/src/sbus_decoder.c)
sdk_app_src(../../drivers/adc/src/analog_input_service.c)
sdk_app_src(../../drivers/can/src/can_bus_hw.c)
sdk_app_src(../../drivers/can/src/can_bus_service.c)
sdk_app_src(../../drivers/dio/src/dio_hw.c)
sdk_app_src(../../drivers/dio/src/dio_service.c)
sdk_app_src(../../drivers/sbus/src/sbus_service.c)
sdk_app_src(../../drivers/sbus/src/sbus_uart_hw.c)
sdk_app_src(../../drivers/status_led/src/status_led_service.c)
sdk_app_src(../../drivers/uart/src/modbus_master_service.c)
sdk_app_src(../../drivers/uart/src/uart_comm_service.c)
sdk_app_src(../../drivers/uart/src/uart_rs485_hw.c)
sdk_app_src(../../devices/src/analog_modbus_device.c)
sdk_app_src(../../devices/src/power_device.c)
sdk_app_src(../../devices/src/servo_drive_canopen.c)
sdk_app_src(../../devices/src/motion_device.c)
sdk_app_src(../../devices/src/can2_stop.c)
sdk_app_src(../../devices/src/steer_endpoint.c)
sdk_app_src(../../devices/src/lift_hydraulic_device.c)
sdk_app_src(../../devices/src/local_io_device.c)
sdk_app_src(../../devices/src/warning_light_device.c)
sdk_app_src(../../remote/src/remote_sbus_mapper.c)
sdk_app_src(../../remote/src/remote_discrete.c)
sdk_app_src(../../remote/src/remote_event_lifecycle.c)
sdk_app_src(../../remote/src/remote_link_fsm.c)
sdk_app_src(../../remote/src/remote_arm_fsm.c)
sdk_app_src(../../remote/src/remote_estop_fsm.c)
sdk_app_src(../../remote/src/remote_gear_fsm.c)
sdk_app_src(../../remote/src/remote_mode_fsm.c)
sdk_app_src(../../remote/src/remote_adjust_fsm.c)
sdk_app_src(../../remote/src/remote_power_fsm.c)
sdk_app_src(../../remote/src/remote_authority_fsm.c)
sdk_app_src(../../remote/src/remote_lights_fsm.c)
sdk_app_src(../../remote/src/remote_manager.c)
sdk_app_src(../../vehicle/src/command_arbiter.c)
sdk_app_src(../../vehicle/src/safety_manager.c)
sdk_app_src(../../vehicle/src/vehicle_command_executor.c)
sdk_app_src(../../vehicle/src/vehicle_state.c)
sdk_app_src(../../control/src/motion_control.c)
sdk_app_src(../../control/src/four_wheel_kinematics.c)
sdk_app_src(../../control/src/motion_setpoint_shaper.c)
sdk_app_src(../../control/src/steering_transition_planner.c)
sdk_app_src(../../control/src/adjust_control.c)
sdk_app_src(../../control/src/lift_soft_stop.c)
sdk_app_src(../../ipc/src/ipc_snapshot.c)
sdk_app_src(../../os/src/ecu_tasks_cpu0.c)
sdk_app_src(../../os/src/ecu_control_snapshot_mailbox.c)

generate_ide_projects()
