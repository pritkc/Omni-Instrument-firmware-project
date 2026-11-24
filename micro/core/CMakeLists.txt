add_library(omni_micro_core STATIC
    src/SampleRing.cpp
    src/DivergenceMonitor.cpp
    src/MicroApp.cpp)
target_include_directories(omni_micro_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(omni_micro_core PUBLIC omni_common PRIVATE omni_firmware_flags)
