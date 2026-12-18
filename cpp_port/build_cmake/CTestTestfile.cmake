# CMake generated Testfile for 
# Source directory: G:/risk/final/experiments/cpp_port
# Build directory: G:/risk/final/experiments/cpp_port/build_cmake
# 
# This file includes the relevant testing commands required for 
# testing this directory and lists subdirectories to be tested as well.
add_test(risk_map "G:/risk/final/experiments/cpp_port/build_cmake/test_risk_map.exe")
set_tests_properties(risk_map PROPERTIES  _BACKTRACE_TRIPLES "G:/risk/final/experiments/cpp_port/CMakeLists.txt;144;add_test;G:/risk/final/experiments/cpp_port/CMakeLists.txt;0;")
add_test(port_parity "G:/risk/final/experiments/cpp_port/build_cmake/test_port_parity.exe")
set_tests_properties(port_parity PROPERTIES  _BACKTRACE_TRIPLES "G:/risk/final/experiments/cpp_port/CMakeLists.txt;145;add_test;G:/risk/final/experiments/cpp_port/CMakeLists.txt;0;")
add_test(sim_smoke_bicycle "G:/risk/final/experiments/cpp_port/build_cmake/rp_sim_runner.exe" "--suite" "smoke" "--plant" "bicycle" "--case" "CH4_CI-7_full_run1" "--out" "G:/risk/final/experiments/cpp_port/build_cmake/smoke_test_out")
set_tests_properties(sim_smoke_bicycle PROPERTIES  _BACKTRACE_TRIPLES "G:/risk/final/experiments/cpp_port/CMakeLists.txt;146;add_test;G:/risk/final/experiments/cpp_port/CMakeLists.txt;0;")
add_test(ch5_python_dll "D:/anaconda/python.exe" "G:/risk/final/experiments/cpp_port/tests/test_ch5_python_dll.py" "G:/risk/final/experiments/cpp_port/build_cmake/risk_planner.dll")
set_tests_properties(ch5_python_dll PROPERTIES  _BACKTRACE_TRIPLES "G:/risk/final/experiments/cpp_port/CMakeLists.txt;148;add_test;G:/risk/final/experiments/cpp_port/CMakeLists.txt;0;")
