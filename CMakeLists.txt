cmake_minimum_required(VERSION 3.25)
project(monza_kala_real_simulation C)

find_package(Python3 COMPONENTS Interpreter REQUIRED)

set(VEHICLE_GLB "${CMAKE_CURRENT_SOURCE_DIR}/models/apocalyptic_off_road_buggy.glb")
set(TRACK_GLB "${CMAKE_CURRENT_SOURCE_DIR}/models/ahvenisto_race_circuit_rallycross_track.glb")
set(SKY_IMAGE "${CMAKE_CURRENT_SOURCE_DIR}/models/skybox.jpeg")
set(MONZA_ASSET_DIR "${CMAKE_CURRENT_BINARY_DIR}/game_assets")
set(MONZA_ASSET_GEN "${MONZA_ASSET_DIR}/generated")
set(MONZA_TOOL_DIR "${CMAKE_CURRENT_SOURCE_DIR}/tools")

set(BUGGY_KMSH "${MONZA_ASSET_DIR}/buggy.kmesh")
set(AHVENISTO_KMSH "${MONZA_ASSET_DIR}/ahvenisto.kmesh")
set(BUGGY_HEADER "${MONZA_ASSET_GEN}/buggy_asset.h")
set(AHVENISTO_HEADER "${MONZA_ASSET_GEN}/ahvenisto_asset.h")
set(COLLISION_HEADER "${MONZA_ASSET_GEN}/map_collision.h")
set(BUGGY_REPORT "${MONZA_ASSET_DIR}/buggy_report.json")
set(TRACK_REPORT "${MONZA_ASSET_DIR}/ahvenisto_report.json")
set(CAR_TEXTURE_HEADER "${MONZA_ASSET_GEN}/car_textures_asset.h")
set(MAP_TEXTURE_HEADER "${MONZA_ASSET_GEN}/map_textures_asset.h")
set(SKYBOX_HEADER "${MONZA_ASSET_GEN}/skybox_asset.h")

add_custom_command(
    OUTPUT
        "${BUGGY_KMSH}" "${AHVENISTO_KMSH}"
        "${BUGGY_HEADER}" "${AHVENISTO_HEADER}" "${COLLISION_HEADER}"
        "${BUGGY_REPORT}" "${TRACK_REPORT}"
    COMMAND "${Python3_EXECUTABLE}" "${MONZA_TOOL_DIR}/glb_to_game_assets.py"
        --vehicle "${VEHICLE_GLB}"
        --track "${TRACK_GLB}"
        --output-dir "${MONZA_ASSET_DIR}"
        --vehicle-scale 0.55
        --track-scale 8.0
        --track-vertical-scale 2.0
    DEPENDS
        "${VEHICLE_GLB}" "${TRACK_GLB}"
        "${MONZA_TOOL_DIR}/glb_to_game_assets.py"
        "${MONZA_TOOL_DIR}/glb_to_kmesh.py"
    VERBATIM
)
add_custom_command(
    OUTPUT "${CAR_TEXTURE_HEADER}"
    COMMAND "${Python3_EXECUTABLE}" "${MONZA_TOOL_DIR}/glb_textures_to_header.py"
        "${VEHICLE_GLB}" --output "${CAR_TEXTURE_HEADER}" --symbol car --max-dimension 256
    DEPENDS "${VEHICLE_GLB}" "${MONZA_TOOL_DIR}/glb_textures_to_header.py"
    VERBATIM
)
add_custom_command(
    OUTPUT "${MAP_TEXTURE_HEADER}"
    COMMAND "${Python3_EXECUTABLE}" "${MONZA_TOOL_DIR}/glb_textures_to_header.py"
        "${TRACK_GLB}" --output "${MAP_TEXTURE_HEADER}" --symbol map --max-dimension 256
    DEPENDS "${TRACK_GLB}" "${MONZA_TOOL_DIR}/glb_textures_to_header.py"
    VERBATIM
)
add_custom_command(
    OUTPUT "${SKYBOX_HEADER}"
    COMMAND "${Python3_EXECUTABLE}" "${MONZA_TOOL_DIR}/image_to_header.py"
        "${SKY_IMAGE}" --output "${SKYBOX_HEADER}"
    DEPENDS "${SKY_IMAGE}" "${MONZA_TOOL_DIR}/image_to_header.py"
    VERBATIM
)

add_custom_target(monza_game_assets DEPENDS
    "${BUGGY_KMSH}" "${AHVENISTO_KMSH}"
    "${BUGGY_HEADER}" "${AHVENISTO_HEADER}" "${COLLISION_HEADER}"
    "${BUGGY_REPORT}" "${TRACK_REPORT}"
    "${CAR_TEXTURE_HEADER}" "${MAP_TEXTURE_HEADER}" "${SKYBOX_HEADER}"
)

add_executable(monza_kala
    src/xbox360/main.c
    src/physics/vehicle.c
    src/physics/track.c
    src/render/mesh.c
    "${BUGGY_HEADER}"
    "${AHVENISTO_HEADER}"
    "${COLLISION_HEADER}"
    "${CAR_TEXTURE_HEADER}"
    "${MAP_TEXTURE_HEADER}"
    "${SKYBOX_HEADER}"
)
add_dependencies(monza_kala monza_game_assets)
target_include_directories(monza_kala PRIVATE
    include src
    "${MONZA_ASSET_GEN}"
)
set_target_properties(monza_kala PROPERTIES
    C_STANDARD 17 C_STANDARD_REQUIRED ON C_EXTENSIONS ON)
target_compile_options(monza_kala PRIVATE -O2 -Wall -Wextra -Werror)
xsdk_add_shaders(monza_kala car.vert car.frag sky.vert sky.frag)
xsdk_add_xex(monza_kala TITLE_ID 0x4D4B5253 NAME "Monza Kala Racing" VERSION 0.4.0.0)
