cmake_minimum_required(VERSION 3.25)
project(monza_kala_real_simulation C)

add_executable(monza_kala
    src/xbox360/main.c
    src/physics/vehicle.c
)
target_include_directories(monza_kala PRIVATE include)
set_target_properties(monza_kala PROPERTIES
    C_STANDARD 17
    C_STANDARD_REQUIRED ON
    C_EXTENSIONS ON
)
target_compile_options(monza_kala PRIVATE -O2 -Wall -Wextra -Werror)
xsdk_add_xex(monza_kala
    TITLE_ID 0x4D4B5253
    NAME "Monza Kala Racing"
    VERSION 0.1.0.1
)
