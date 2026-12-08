idf_component_register(SRCS "main.cpp" "ik_5bar.cpp" "stem_controller.cpp" "stem_module.cpp" "seat_swivel.cpp" "stem_seat.cpp"
                       INCLUDE_DIRS "."
                       REQUIRES can_bus eyou_motor paired_eyou_actuator motor_actuator nvs cli
                                esp32-p4-eth coredump dispatcher ota rtps cdr rammp_rtps_messages
                                stream_frame task
                                usb_device esp_tinyusb espcoredump app_update esp_timer)
