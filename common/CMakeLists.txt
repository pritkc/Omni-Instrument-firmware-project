# Shared protocol, CRC, receiver rules, age contract, signal model and the
# working copy of CurrentMismatchMonitor. Firmware-style flags (no exceptions/RTTI).
add_library(omni_common STATIC
    src/crc8.cpp
    src/protocol.cpp
    src/rx_channel.cpp
    src/signal_model.cpp
    src/tx_queue.cpp
    src/CurrentMismatchMonitor.cpp)
target_include_directories(omni_common PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(omni_common PRIVATE omni_firmware_flags)
