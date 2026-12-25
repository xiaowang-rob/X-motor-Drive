add_subdirectory(protocol)

# TIM1 control and capture share a 25 us half-period, including in Debug.
set(XDR_HOT_OPT "O2" CACHE STRING "Optimization of the TIM1 control path in Release")
set_property(CACHE XDR_HOT_OPT PROPERTY STRINGS Os O2 O3)
if(NOT XDR_HOT_OPT MATCHES "^(Os|O2|O3)$")
    message(FATAL_ERROR "XDR_HOT_OPT must be Os, O2 or O3")
endif()
set_source_files_properties(
        motor/calibration/mc_rl.c motor/calibration/xmotor_calib.c
        motor/mc_motor.c motor/control/mc_controller.c motor/control/mc_motion.c
        motor/control/mc_pwm.c motor/sensor/mc_sensor.c services/gate_drv.c abs/sample.c
        PROPERTIES COMPILE_OPTIONS "-$<IF:$<CONFIG:Release>,${XDR_HOT_OPT},O2>")

# ---------------------------------------------------------------------------
# 抽象接口层：abs/ 里的设备抽象头 + utils/ 里的通用工具头。
# BSP 与业务层都只依赖这里的声明，不直接依赖对方实现。
# ---------------------------------------------------------------------------
add_library(motor_interfaces INTERFACE)
target_include_directories(motor_interfaces INTERFACE
        "${CMAKE_CURRENT_SOURCE_DIR}/abs"
        "${CMAKE_CURRENT_SOURCE_DIR}/utils"
)
target_link_libraries(motor_interfaces INTERFACE protocol)

# ---------------------------------------------------------------------------
# 电机算法层。observer/reference/ 是重构前的参考实现，按该目录 README 的
# 约定不进入构建。
# ---------------------------------------------------------------------------
add_library(motor_drive STATIC
        motor/mc_motor.c
        motor/calibration/mc_mechanical.c
        motor/calibration/mc_psif.c
        motor/calibration/mc_psif_sample.c
        motor/calibration/mc_psif_live.c
        motor/calibration/mc_psif_replay.c
        motor/calibration/mc_rl.c
        motor/calibration/tune_alg.c
        motor/calibration/xmotor_calib.c
        motor/command/mc_command.c
        motor/common/mit.c
        motor/common/pid.c
        motor/common/pll.c
        motor/control/mc_controller.c
        motor/control/mc_motion.c
        motor/control/mc_ripple.c
        motor/control/mc_pwm.c
        motor/core/mc_config.c
        motor/sensor/mc_sensor.c
        motor/sensor/observer/mc_active_flux.c
        motor/sensor/observer/mc_sensorless.c
        utils/crc.c
        utils/filter.c
        utils/tune_common.c
)

target_include_directories(motor_drive PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}/motor/calibration"
        "${CMAKE_CURRENT_SOURCE_DIR}/motor"
        "${CMAKE_CURRENT_SOURCE_DIR}/utils"
)

target_link_libraries(motor_drive PUBLIC bsp protocol)
# Normal RL, precision RL and read-only diagnostics all use the spectral path.
option(XDR_LEGACY_RL_SWEEP "Include the legacy RL comparison algorithm" OFF)
if(NOT XDR_LEGACY_RL_SWEEP)
    target_compile_definitions(motor_drive PUBLIC XDR_SPECTRAL_RL_ONLY=1)
endif()
# Limit IPO to the algorithm archive. Leave ISR entry points, HAL and USB
# in separate translation units, and keep Debug free of LTO.
option(XDR_MOTOR_LTO "Link-time optimization for Release motor algorithms" ON)
if(XDR_MOTOR_LTO)
    set_property(TARGET motor_drive PROPERTY INTERPROCEDURAL_OPTIMIZATION_RELEASE ON)
    # Windows Arm GCC can fail to rename the temporary object in parallel LTO.
    # Serialize just the final LTO step, leaving Ninja compilation parallel.
    if(CMAKE_HOST_WIN32 AND CMAKE_C_COMPILER_ID STREQUAL "GNU")
        target_link_options(motor_drive INTERFACE $<$<CONFIG:Release>:-flto=1>)
    endif()
endif()
target_compile_definitions(motor_drive PRIVATE $<$<NOT:$<CONFIG:Debug>>:NDEBUG>)

# ---------------------------------------------------------------------------
# 服务层：通用工具、设备抽象实现、业务服务。
# ---------------------------------------------------------------------------
add_library(motor_services STATIC
        utils/memory_pool.c
        utils/queue.c
        abs/bus_com.c
        abs/enc.c
        abs/led.c
        abs/pwm.c
        abs/sample.c
        abs/storage.c
        abs/uart_com.c
        abs/usb_com.c
        services/comm.c
        services/enc_manager.c
        services/psif_service.c
        services/enc_sincos_cal.c
        services/gate_drv.c
        services/obsdata.c
        services/parameters.c
        services/fault_log.c
)

target_include_directories(motor_services PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}/services"
)

target_link_libraries(motor_services PUBLIC motor_drive motor_interfaces)

# ---------------------------------------------------------------------------
# 应用层：组装上面各层，提供 app_main_* 入口（不定义 main）。
# ---------------------------------------------------------------------------
add_subdirectory(app)
