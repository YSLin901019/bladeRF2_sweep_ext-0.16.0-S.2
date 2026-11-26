cmake_minimum_required(VERSION 3.10...3.27)
project(libbladeRF_test_sweep_plan C)

set(INCLUDES
        ${libbladeRF_SOURCE_DIR}/include
        ${libbladeRF_SOURCE_DIR}/src/board/bladerf2
)

set(SRC
        main.c
        ${libbladeRF_SOURCE_DIR}/src/board/bladerf2/sweep_plan.c
)

include_directories(${INCLUDES})
add_executable(libbladeRF_test_sweep_plan ${SRC})
target_link_libraries(libbladeRF_test_sweep_plan libbladerf_shared)
