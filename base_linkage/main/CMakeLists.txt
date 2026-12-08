# The chair build: the seat code comes from STEM_V3/main (one copy, also built there),
# compiled in when CONFIG_BASE_WITH_SEAT (menuconfig, default on).
set(SEAT_DIR "${CMAKE_CURRENT_LIST_DIR}/../../STEM_V3/main")
set(SEAT_SRCS
  "${SEAT_DIR}/ik_5bar.cpp" "${SEAT_DIR}/stem_controller.cpp" "${SEAT_DIR}/stem_module.cpp"
  "${SEAT_DIR}/seat_swivel.cpp" "${SEAT_DIR}/stem_seat.cpp")
idf_component_register(SRCS "main.cpp" "base_controller.cpp" "base_module.cpp" "wheel_drive.cpp" "drive_controller.cpp" "joystick_link.cpp" "pose_runner.cpp"
                            ${SEAT_SRCS}
                       INCLUDE_DIRS "." "${SEAT_DIR}"
                       REQUIRES can_bus eyou_motor ds402_velocity_motor paired_eyou_actuator motor_actuator cli logger nvs
                                coredump dispatcher ota stream_frame task
                                usb_device esp_tinyusb espcoredump app_update esp_timer esp_app_format
                                ethernet rtps cdr timer format rammp_rtps_messages)
