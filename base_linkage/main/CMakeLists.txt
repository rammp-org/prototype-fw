idf_component_register(SRCS "main.cpp" "base_controller.cpp" "base_module.cpp" "wheel_drive.cpp" "drive_controller.cpp" "joystick_link.cpp"
                       INCLUDE_DIRS "."
                       REQUIRES can_bus eyou_motor ds402_velocity_motor cli logger nvs
                                coredump dispatcher ota stream_frame task
                                usb_device esp_tinyusb espcoredump app_update esp_timer esp_app_format
                                ethernet rtps cdr timer format rammp_rtps_messages)
