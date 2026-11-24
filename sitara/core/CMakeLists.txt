add_library(omni_sitara_core STATIC
    src/FaultManager.cpp
    src/StateMachine.cpp
    src/CommsRouter.cpp
    src/SitaraApp.cpp)
target_include_directories(omni_sitara_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(omni_sitara_core PUBLIC omni_common PRIVATE omni_firmware_flags)
