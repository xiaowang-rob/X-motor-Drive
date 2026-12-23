# 应用层：app_main_init / app_main_start 由板级 main 调用，不在这里定义 main。
set(MOTOR_DRIVE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/..")

add_library(app OBJECT
        app_main.c
        app_cmd.c
)

set_source_files_properties(app_main.c PROPERTIES COMPILE_OPTIONS "-O2")

target_include_directories(app PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}"
)

# 其余头文件由依赖目标传递：protocol 提供协议表，motor_drive 提供算法头，
# motor_services 提供 services/abs/utils，bsp 提供板级驱动头。
target_link_libraries(app PUBLIC protocol motor_drive motor_services bsp)

option(XDR_PSIF_REPLAY "Expose the idle-only simulated Psif window replay endpoint" OFF)
if(XDR_PSIF_REPLAY)
    target_compile_definitions(app PRIVATE XDR_PSIF_REPLAY=1)
endif()
option(XDR_AF_MONITOR "Capture active flux diagnostics without controlling the motor" OFF)
if(XDR_AF_MONITOR)
    if(XDR_PRODUCTION)
        message(FATAL_ERROR "XDR_AF_MONITOR is restricted to diagnostic builds")
    endif()
    target_sources(app PRIVATE af_monitor.c ../motor/sensor/observer/mc_sliding.c
        ../motor/sensor/observer/mc_hfi.c)
    target_compile_definitions(app PRIVATE XDR_AF_MONITOR=1)
endif()
