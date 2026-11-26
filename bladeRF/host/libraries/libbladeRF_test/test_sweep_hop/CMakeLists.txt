if(${CMAKE_SYSTEM_NAME} MATCHES "Linux")
    cmake_minimum_required(VERSION 3.10...3.27)
    project(libbladeRF_test_sweep_hop C)

    include_directories(${libbladeRF_SOURCE_DIR}/include)
    add_executable(libbladeRF_test_sweep_hop main.c)
    find_package(Threads REQUIRED)
    target_link_libraries(libbladeRF_test_sweep_hop libbladerf_shared ${CMAKE_THREAD_LIBS_INIT})
endif()
