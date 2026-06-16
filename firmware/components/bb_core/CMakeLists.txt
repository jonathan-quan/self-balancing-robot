# Hardware-independent control core. No ESP-IDF dependencies on purpose:
# the same sources are compiled natively by firmware/test/host.
idf_component_register(
    SRCS "src/bb_imu.c" "src/bb_pid.c" "src/bb_ctrl.c" "src/bb_cmd.c"
    INCLUDE_DIRS "include"
)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra -Werror)
