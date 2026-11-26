if(${CMAKE_SYSTEM_NAME} MATCHES "Linux")
    cmake_minimum_required(VERSION 3.10...3.27)
    project(libbladeRF_test_sweep_retune C)

    include_directories(${libbladeRF_SOURCE_DIR}/include)
    add_executable(libbladeRF_test_sweep_retune main.c)
    target_link_libraries(libbladeRF_test_sweep_retune libbladerf_shared)
endif()
