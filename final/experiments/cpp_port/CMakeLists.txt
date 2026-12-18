cmake_minimum_required(VERSION 3.16)
project(risk_planner LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

# 外部求解器与 acados 库路径（保持只读引用）
set(ACADOS_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../vendor/acados" CACHE PATH "Path to acados installation")
set(ACADOS_GEN_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../MCTS_risk-based-CBF_exp/c_generated_code_5obs_footprint_rotated_local_radius" CACHE PATH "Path to generated acados solver")

# Older generated headers omit the sample period. Read their uniform grid from
# the matching solver so linking a different generation also changes the API default.
set(solver_prefix "${ACADOS_GEN_DIR}/acados_solver_cbf_mpc_model")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${solver_prefix}.h" "${solver_prefix}.c")
file(STRINGS "${solver_prefix}.h" solver_ts_macro REGEX "^#define[ \t]+CBF_MPC_MODEL_TS_S[ \t]+")
if(NOT solver_ts_macro)
    file(READ "${solver_prefix}.c" solver_source)
    if(NOT solver_source MATCHES "double time_step = ([0-9.eE+-]+);")
        message(FATAL_ERROR "Cannot determine the uniform MPC sampling interval in ${solver_prefix}.c")
    endif()
    set_property(SOURCE src/mpc_controller.cpp APPEND PROPERTY COMPILE_DEFINITIONS
        "CBF_MPC_MODEL_TS_S=${CMAKE_MATCH_1}")
endif()

set(ACADOS_INC_DIRS
    "${ACADOS_GEN_DIR}"
    "${ACADOS_ROOT}/include"
    "${ACADOS_ROOT}/include/acados"
    "${ACADOS_ROOT}/include/blasfeo/include"
    "${ACADOS_ROOT}/include/hpipm/include"
)

set(ACADOS_LIBS
    "${ACADOS_ROOT}/lib/acados.lib"
    "${ACADOS_ROOT}/lib/hpipm.lib"
    "${ACADOS_ROOT}/lib/blasfeo.lib"
)

set(ACADOS_MODEL_SOURCES
    "${ACADOS_GEN_DIR}/cbf_mpc_model_model/cbf_mpc_model_expl_ode_fun.c"
    "${ACADOS_GEN_DIR}/cbf_mpc_model_model/cbf_mpc_model_expl_vde_forw.c"
    "${ACADOS_GEN_DIR}/cbf_mpc_model_model/cbf_mpc_model_expl_vde_adj.c"
    "${ACADOS_GEN_DIR}/cbf_mpc_model_constraints/cbf_mpc_model_constr_h_fun_jac_uxt_zt.c"
    "${ACADOS_GEN_DIR}/cbf_mpc_model_constraints/cbf_mpc_model_constr_h_fun.c"
    "${ACADOS_GEN_DIR}/cbf_mpc_model_constraints/cbf_mpc_model_constr_h_0_fun_jac_uxt_zt.c"
    "${ACADOS_GEN_DIR}/cbf_mpc_model_constraints/cbf_mpc_model_constr_h_0_fun.c"
    "${ACADOS_GEN_DIR}/cbf_mpc_model_cost/cbf_mpc_model_cost_y_0_fun.c"
    "${ACADOS_GEN_DIR}/cbf_mpc_model_cost/cbf_mpc_model_cost_y_0_fun_jac_ut_xt.c"
    "${ACADOS_GEN_DIR}/cbf_mpc_model_cost/cbf_mpc_model_cost_y_0_hess.c"
    "${ACADOS_GEN_DIR}/cbf_mpc_model_cost/cbf_mpc_model_cost_y_fun.c"
    "${ACADOS_GEN_DIR}/cbf_mpc_model_cost/cbf_mpc_model_cost_y_fun_jac_ut_xt.c"
    "${ACADOS_GEN_DIR}/cbf_mpc_model_cost/cbf_mpc_model_cost_y_hess.c"
    "${ACADOS_GEN_DIR}/cbf_mpc_model_cost/cbf_mpc_model_cost_y_e_fun.c"
    "${ACADOS_GEN_DIR}/cbf_mpc_model_cost/cbf_mpc_model_cost_y_e_fun_jac_ut_xt.c"
    "${ACADOS_GEN_DIR}/cbf_mpc_model_cost/cbf_mpc_model_cost_y_e_hess.c"
    "${ACADOS_GEN_DIR}/acados_solver_cbf_mpc_model.c"
)

if(EXISTS "${ACADOS_GEN_DIR}/cbf_mpc_model_constraints/cbf_mpc_model_constr_h_e_fun.c")
    list(APPEND ACADOS_MODEL_SOURCES
        "${ACADOS_GEN_DIR}/cbf_mpc_model_constraints/cbf_mpc_model_constr_h_e_fun.c"
        "${ACADOS_GEN_DIR}/cbf_mpc_model_constraints/cbf_mpc_model_constr_h_e_fun_jac_uxt_zt.c")
endif()
add_library(cbf_mpc_acados_objs OBJECT ${ACADOS_MODEL_SOURCES})
target_include_directories(cbf_mpc_acados_objs PRIVATE ${ACADOS_INC_DIRS})
target_compile_definitions(cbf_mpc_acados_objs PRIVATE STATIC_LINKED)
if(MINGW OR CMAKE_C_COMPILER_ID MATCHES "GNU")
    target_compile_options(cbf_mpc_acados_objs PRIVATE -O3 -w)
endif()

set(RP_CORE_SOURCES
    src/conflict_amplitude.cpp
    src/predictive_barrier.cpp
    src/traffic_baselines.cpp
    src/risk_map.cpp
    src/reference_line.cpp
    src/predictor.cpp
    src/long_horizon_planner.cpp
    src/mpc_controller.cpp
    src/planner_core.cpp
)

# 静态库：供纯 C++ 仿真后端与单元测试直连
add_library(risk_planner STATIC
    ${RP_CORE_SOURCES}
    $<TARGET_OBJECTS:cbf_mpc_acados_objs>
)
target_include_directories(risk_planner
    PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include"
    PRIVATE ${ACADOS_INC_DIRS}
)
target_link_libraries(risk_planner PUBLIC ${ACADOS_LIBS})
if(MSVC)
    target_compile_options(risk_planner PRIVATE /W4 /O2 /utf-8)
else()
    target_compile_options(risk_planner PRIVATE -Wall -Wextra -O3 -Wno-missing-field-initializers)
endif()

# 动态库（架构 4）：risk_planner.dll 供第 5 章 Python ctypes / 外部框架接入
add_library(risk_planner_shared SHARED
    ${RP_CORE_SOURCES}
    $<TARGET_OBJECTS:cbf_mpc_acados_objs>
)
set_target_properties(risk_planner_shared PROPERTIES
    OUTPUT_NAME "risk_planner"
    PREFIX ""
    WINDOWS_EXPORT_ALL_SYMBOLS OFF
)
target_compile_definitions(risk_planner_shared PRIVATE RISK_PLANNER_SHARED RISK_PLANNER_EXPORTS)
target_include_directories(risk_planner_shared
    PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include"
    PRIVATE ${ACADOS_INC_DIRS}
)
target_link_libraries(risk_planner_shared PRIVATE ${ACADOS_LIBS})
if(WIN32 AND MINGW)
    target_link_options(risk_planner_shared PRIVATE -static -static-libgcc -static-libstdc++)
endif()
if(NOT MSVC)
    target_compile_options(risk_planner_shared PRIVATE -Wall -Wextra -O3 -Wno-missing-field-initializers)
endif()

# 单元测试与架构 2 / 4 目标
add_executable(test_risk_map tests/test_risk_map.cpp)
target_include_directories(test_risk_map PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
target_link_libraries(test_risk_map PRIVATE risk_planner)

add_executable(test_rear_vehicle_risk tests/test_rear_vehicle_risk.cpp)
target_include_directories(test_rear_vehicle_risk PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
add_executable(test_rear_planner tests/test_rear_planner.cpp)
target_link_libraries(test_rear_planner PRIVATE risk_planner)

add_executable(test_port_parity tests/test_port_parity.cpp sim/plants/bicycle_plant.cpp sim/analysis/metrics.cpp)
target_include_directories(test_port_parity PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/sim")
target_link_libraries(test_port_parity PRIVATE risk_planner)

# 架构 2 主后端：纯 C++ 参数化场景引擎 + 外部 CarSim 2020 C API / Bicycle 回退
set(CARSIM_COMMON_DIR "G:/CarsimDocuments/CarSim2020.0_Data/Extensions/User_Tire/Common" CACHE PATH "CarSim Common C API headers")
add_library(carsim_vs_api OBJECT sim/plants/vs_api_shim.c)
target_include_directories(carsim_vs_api PRIVATE "${CARSIM_COMMON_DIR}")
if(MINGW OR CMAKE_C_COMPILER_ID MATCHES "GNU")
    target_compile_options(carsim_vs_api PRIVATE -O2 -w)
endif()

add_executable(rp_sim_runner
    apps/rp_sim_runner.cpp
    sim/analysis/viewer_trace.cpp
    sim/scenarios/scenario_engine.cpp
    sim/scenarios/v2_scenarios.cpp
    sim/plants/bicycle_plant.cpp
    sim/plants/carsim_plant.cpp
    sim/analysis/metrics.cpp
    $<TARGET_OBJECTS:carsim_vs_api>
)
target_include_directories(rp_sim_runner PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    "${CMAKE_CURRENT_SOURCE_DIR}/sim"
    "${CARSIM_COMMON_DIR}"
)
target_link_libraries(rp_sim_runner PRIVATE risk_planner)

add_executable(carsim_brake_probe EXCLUDE_FROM_ALL
    apps/carsim_brake_probe.cpp sim/plants/carsim_plant.cpp $<TARGET_OBJECTS:carsim_vs_api>)
target_include_directories(carsim_brake_probe PRIVATE include src sim "${CARSIM_COMMON_DIR}")
if(WIN32 AND MINGW)
    target_link_options(carsim_brake_probe PRIVATE -static -static-libgcc -static-libstdc++)
endif()

add_executable(test_brake_supervisor tests/test_brake_supervisor.cpp)
target_include_directories(test_brake_supervisor PRIVATE include src)
if(WIN32 AND MINGW)
    target_link_options(test_brake_supervisor PRIVATE -static -static-libgcc -static-libstdc++)
endif()
add_test(NAME brake_supervisor COMMAND test_brake_supervisor)

add_executable(test_lead_transport tests/test_lead_transport.cpp)
target_include_directories(test_lead_transport PRIVATE src ${ACADOS_INC_DIRS})
target_link_libraries(test_lead_transport PRIVATE risk_planner)
if(WIN32 AND MINGW)
    target_link_options(test_lead_transport PRIVATE -static -static-libgcc -static-libstdc++)
endif()
add_test(NAME lead_transport COMMAND test_lead_transport)

# Inject stale or nonfinite solver output only into this explicit CarSim
# regression binary; the production runner links the unmodified solver.
if(MINGW)
    add_executable(test_carsim_fault_stop EXCLUDE_FROM_ALL
        tests/test_carsim_fault_stop.cpp sim/plants/carsim_plant.cpp
        $<TARGET_OBJECTS:carsim_vs_api>)
    target_include_directories(test_carsim_fault_stop PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/sim ${CARSIM_COMMON_DIR} ${ACADOS_INC_DIRS})
    target_link_libraries(test_carsim_fault_stop PRIVATE risk_planner)
    target_link_options(test_carsim_fault_stop PRIVATE -Wl,--wrap=cbf_mpc_model_acados_solve
        -static -static-libgcc -static-libstdc++)
endif()

# Replay production UCT decisions in closed loop, then compare each selected frame
# with a read-only exact oracle. Build this diagnostic executable explicitly.
add_executable(evaluate_mcts_root EXCLUDE_FROM_ALL
    apps/rp_sim_runner.cpp
    sim/analysis/viewer_trace.cpp
    sim/scenarios/scenario_engine.cpp
    sim/scenarios/v2_scenarios.cpp
    sim/plants/bicycle_plant.cpp
    sim/plants/carsim_plant.cpp
    sim/analysis/metrics.cpp
    ${RP_CORE_SOURCES}
    $<TARGET_OBJECTS:cbf_mpc_acados_objs>
    $<TARGET_OBJECTS:carsim_vs_api>
)
target_compile_definitions(evaluate_mcts_root PRIVATE RP_MCTS_OFFLINE_EVAL)
target_include_directories(evaluate_mcts_root PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    "${CMAKE_CURRENT_SOURCE_DIR}/sim"
    "${CARSIM_COMMON_DIR}"
    ${ACADOS_INC_DIRS}
)
target_link_libraries(evaluate_mcts_root PRIVATE ${ACADOS_LIBS})
if(MSVC)
    target_compile_options(evaluate_mcts_root PRIVATE /W4 /O2 /utf-8)
else()
    target_compile_options(evaluate_mcts_root PRIVATE -Wall -Wextra -O3 -Wno-missing-field-initializers)
endif()

if(WIN32 AND MINGW)
    target_link_options(test_risk_map PRIVATE -static -static-libgcc -static-libstdc++)
    target_link_options(test_rear_vehicle_risk PRIVATE -static -static-libgcc -static-libstdc++)
    target_link_options(test_rear_planner PRIVATE -static -static-libgcc -static-libstdc++)
    target_link_options(test_port_parity PRIVATE -static -static-libgcc -static-libstdc++)
    target_link_options(rp_sim_runner PRIVATE -static -static-libgcc -static-libstdc++)
    target_link_options(evaluate_mcts_root PRIVATE -static -static-libgcc -static-libstdc++)
endif()

add_executable(test_frozen_uct tests/test_frozen_uct.cpp)
target_include_directories(test_frozen_uct PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
if(WIN32 AND MINGW)
    target_link_options(test_frozen_uct PRIVATE -static -static-libgcc -static-libstdc++)
endif()

add_executable(test_bounded_search tests/test_bounded_search.cpp)
target_include_directories(test_bounded_search PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
if(WIN32 AND MINGW)
    target_link_options(test_bounded_search PRIVATE -static -static-libgcc -static-libstdc++)
endif()

enable_testing()
add_executable(test_road_comfort_band tests/test_road_comfort_band.cpp)
target_include_directories(test_road_comfort_band PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
target_link_libraries(test_road_comfort_band PRIVATE risk_planner)
if(WIN32 AND MINGW)
    target_link_options(test_road_comfort_band PRIVATE -static -static-libgcc -static-libstdc++)
endif()
add_test(NAME road_comfort_band COMMAND test_road_comfort_band)
add_executable(test_front_rotated_kernel tests/test_front_rotated_kernel.cpp)
target_include_directories(test_front_rotated_kernel PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src" ${ACADOS_INC_DIRS})
target_link_libraries(test_front_rotated_kernel PRIVATE risk_planner)
if(WIN32 AND MINGW)
    target_link_options(test_front_rotated_kernel PRIVATE -static -static-libgcc -static-libstdc++)
endif()
add_test(NAME front_rotated_kernel COMMAND test_front_rotated_kernel)
add_executable(test_conflict_amplitude tests/test_conflict_amplitude.cpp)
target_include_directories(test_conflict_amplitude PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
target_link_libraries(test_conflict_amplitude PRIVATE risk_planner)
if(WIN32 AND MINGW)
    target_link_options(test_conflict_amplitude PRIVATE -static -static-libgcc -static-libstdc++)
endif()
add_test(NAME conflict_amplitude COMMAND test_conflict_amplitude)
if(EXISTS "${ACADOS_GEN_DIR}/cbf_mpc_model_constraints/cbf_mpc_model_constr_h_e_fun.c")
    add_executable(test_vehicle_footprint tests/test_vehicle_footprint.cpp
        "${ACADOS_GEN_DIR}/cbf_mpc_model_constraints/cbf_mpc_model_constr_h_fun.c"
        "${ACADOS_GEN_DIR}/cbf_mpc_model_constraints/cbf_mpc_model_constr_h_e_fun.c")
    target_include_directories(test_vehicle_footprint PRIVATE include ${ACADOS_INC_DIRS})
    if(WIN32 AND MINGW)
        target_link_options(test_vehicle_footprint PRIVATE -static -static-libgcc -static-libstdc++)
    endif()
    add_test(NAME vehicle_footprint COMMAND test_vehicle_footprint)
endif()
add_executable(test_traffic_baselines tests/test_traffic_baselines.cpp)
target_include_directories(test_traffic_baselines PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
target_link_libraries(test_traffic_baselines PRIVATE risk_planner)
if(WIN32 AND MINGW)
    target_link_options(test_traffic_baselines PRIVATE -static -static-libgcc -static-libstdc++)
endif()
add_test(NAME traffic_baselines COMMAND test_traffic_baselines)
add_executable(test_v2_scenarios tests/test_v2_scenarios.cpp sim/scenarios/scenario_engine.cpp sim/scenarios/v2_scenarios.cpp)
target_include_directories(test_v2_scenarios PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src" "${CMAKE_CURRENT_SOURCE_DIR}/sim")
target_link_libraries(test_v2_scenarios PRIVATE risk_planner)
if(WIN32 AND MINGW)
    target_link_options(test_v2_scenarios PRIVATE -static -static-libgcc -static-libstdc++)
endif()
add_test(NAME v2_scenarios COMMAND test_v2_scenarios "${CMAKE_CURRENT_SOURCE_DIR}/../scenarios/scenario_quantiles.csv")
add_test(NAME typical_scenarios COMMAND test_v2_scenarios)
add_executable(test_actor_overrides tests/test_actor_overrides.cpp sim/scenarios/scenario_engine.cpp sim/scenarios/v2_scenarios.cpp)
target_include_directories(test_actor_overrides PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src" "${CMAKE_CURRENT_SOURCE_DIR}/sim")
target_link_libraries(test_actor_overrides PRIVATE risk_planner)
if(WIN32 AND MINGW)
    target_link_options(test_actor_overrides PRIVATE -static -static-libgcc -static-libstdc++)
endif()
add_test(NAME actor_overrides COMMAND test_actor_overrides)
add_test(NAME frozen_uct COMMAND test_frozen_uct)
add_test(NAME bounded_search COMMAND test_bounded_search)
add_test(NAME risk_map COMMAND test_risk_map)
add_test(NAME rear_vehicle_risk COMMAND test_rear_vehicle_risk)
add_test(NAME rear_planner COMMAND test_rear_planner)
add_test(NAME port_parity COMMAND test_port_parity)
add_test(NAME sim_smoke_bicycle COMMAND rp_sim_runner --suite smoke --plant bicycle --case CH4_CI-7_full_run1 --out "${CMAKE_CURRENT_BINARY_DIR}/smoke_test_out")
find_package(Python3 QUIET COMPONENTS Interpreter)
if(Python3_Interpreter_FOUND)
    add_test(NAME mcts_runner_options COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_mcts_runner_options.py" "$<TARGET_FILE:rp_sim_runner>")
    add_test(NAME viewer_scenario_settings COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_viewer_scenario_settings.py")
    add_test(NAME ch5_python_dll COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_ch5_python_dll.py" "$<TARGET_FILE:risk_planner_shared>")
endif()
