include(GoogleTest)

# Unit tests (Gate 2): every test name starts with "unit.".
add_executable(unit_tests
    unit/test_header_api.cpp
    unit/test_protocol.cpp
    unit/test_rx_channel.cpp
    unit/test_age_and_signal_model.cpp
    unit/test_cmm.cpp
    unit/test_divergence_monitor.cpp
    unit/test_micro_app.cpp
    unit/test_state_machine.cpp
    unit/test_tx_queue_and_senders.cpp
    unit/test_comms_router.cpp
    unit/test_sitara_app.cpp)
target_include_directories(unit_tests PRIVATE sil)
target_link_libraries(unit_tests PRIVATE omni_micro_core omni_sim omni_warnings GTest::gtest_main)
gtest_discover_tests(unit_tests TEST_PREFIX "unit.")

# SIL scenarios (Gate 3): every test name starts with "sil." and contains its
# SIL_NNN_ ID from tests/sil/scenarios.txt.
add_executable(sil_tests
    sil/test_sil_start_run_stop.cpp
    sil/test_sil_state_machine.cpp
    sil/test_sil_cmm.cpp
    sil/test_sil_micro.cpp
    sil/test_sil_can.cpp)
target_include_directories(sil_tests PRIVATE sil)
target_link_libraries(sil_tests PRIVATE omni_micro_core omni_sim omni_warnings GTest::gtest_main)
gtest_discover_tests(sil_tests TEST_PREFIX "sil.")
