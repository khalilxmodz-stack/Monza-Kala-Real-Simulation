cmake_minimum_required(VERSION 3.25)
project(monza_kala_real_simulation C)

find_package(Python3 COMPONENTS Interpreter REQUIRED)

set(BMW_GLB "\${CMAKE_CURRENT_SOURCE_DIR}/models/low_poly_car_-_bmw_e30_1985_white.glb")
set(KMSH_OUT "\${CMAKE_CURRENT_BINARY_DIR}/assets/bmw_e30.kmesh")
set(KMSH_HEADER "\${CMAKE_CURRENT_BINARY_DIR}/generated/bmw_e30_asset.h")
set(KMSH_REPORT "\${CMAKE_CURRENT_BINARY_DIR}/assets/bmw_e30_report.json")

add_custom_command(
    OUTPUT "\${KMSH_HEADER}" "\${KMSH_OUT}" "\${KMSH_REPORT}"
    COMMAND "\${Python3_EXECUTABLE}" "\${CMAKE_CURRENT_SOURCE_DIR}/tools/glb_to_kmesh.py"
        "\${BMW_GLB}" --output "\${KMSH_OUT}" --header "\${KMSH_HEADER}" --report "\${KMSH_REPORT}"
    DEPENDS "\${BMW_GLB}" "\${CMAKE_CURRENT_SOURCE_DIR}/tools/glb_to_kmesh.py"
    VERBATIM
)
add_custom_target(monza_bmw_asset DEPENDS "\${KMSH_HEADER}" "\${KMSH_OUT}" "\${KMSH_REPORT}")

add_executable(monza_kala
    src/xbox360/main.c
    src/physics/vehicle.c
    src/physics/track.c
    src/render/mesh.c
    "\${KMSH_HEADER}"
)
add_dependencies(monza_kala monza_bmw_asset)
target_include_directories(monza_kala PRIVATE include src "\${CMAKE_CURRENT_BINARY_DIR}/generated")
set_target_properties(monza_kala PROPERTIES C_STANDARD 17 C_STANDARD_REQUIRED ON C_EXTENSIONS ON)
target_compile_options(monza_kala PRIVATE -O2 -Wall -Wextra -Werror)
xsdk_add_shaders(monza_kala car.vert car.frag)
xsdk_add_xex(monza_kala TITLE_ID 0x4D4B5253 NAME "Monza Kala Racing" VERSION 0.2.0.1)
