cmake_minimum_required(VERSION 3.10...3.27)
project(libbladeRF_test_sweep_stream C)

set(INCLUDES
        ${libbladeRF_SOURCE_DIR}/include
)

set(SRC
        main.c
)

include_directories(${INCLUDES})
add_executable(libbladeRF_test_sweep_stream ${SRC})
target_link_libraries(libbladeRF_test_sweep_stream libbladerf_shared m)
