idf_component_register(
    SRCS "main.c" "control_task.c" "console.c" "mpu6050.c" "motors.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES bb_core esp_driver_i2c esp_driver_ledc esp_driver_gpio esp_timer
)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra -Werror)

# Optional board header force-included ahead of bb_config.h, e.g.
#   idf.py -DBB_CONFIG_OVERRIDE=config_examples/board_override_example.h build
# Clear it again with: idf.py -UBB_CONFIG_OVERRIDE reconfigure
if(BB_CONFIG_OVERRIDE)
    get_filename_component(bb_override "${BB_CONFIG_OVERRIDE}" ABSOLUTE BASE_DIR "${CMAKE_SOURCE_DIR}")
    if(NOT EXISTS "${bb_override}")
        message(FATAL_ERROR "BB_CONFIG_OVERRIDE not found: ${bb_override}")
    endif()
    message(WARNING "bb_config.h pins/enable overridden by ${bb_override}")
    target_compile_options(${COMPONENT_LIB} PRIVATE -include "${bb_override}")
endif()
