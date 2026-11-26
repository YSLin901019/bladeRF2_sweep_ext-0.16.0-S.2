cmake_minimum_required(VERSION 3.10...3.27)
project(libbladeRF_test_sweep_frame C)

set(INCLUDES
        ${libbladeRF_SOURCE_DIR}/include
        ${libbladeRF_SOURCE_DIR}/src
        ${libbladeRF_SOURCE_DIR}/src/board/bladerf2
        ${BLADERF_FPGA_COMMON_INCLUDE_DIR}
        ${CMAKE_CURRENT_SOURCE_DIR}/../../../../fpga_common/include
)

set(SRC
        main.c
        ${libbladeRF_SOURCE_DIR}/src/board/bladerf2/sweep_frame_parser.c
)

include_directories(${INCLUDES})
add_executable(libbladeRF_test_sweep_frame ${SRC})
target_link_libraries(libbladeRF_test_sweep_frame libbladerf_shared)
