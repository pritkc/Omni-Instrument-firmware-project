# Host-only simulation fakes (may use the standard library freely).
add_library(omni_sim STATIC
    src/InMemoryCanBus.cpp
    src/MotorModel.cpp
    src/FakeAlgorithm.cpp)
target_include_directories(omni_sim PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(omni_sim PUBLIC omni_common omni_sitara_core PRIVATE omni_warnings)
