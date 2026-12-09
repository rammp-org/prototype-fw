# EyouService / eyou_protocol.hpp come from the motor's webapp example (used as-is)
idf_component_register(SRCS "main.cpp"
                       INCLUDE_DIRS "." "../../components/eyou_motor/webapp_example/main"
                       REQUIRES eyou_motor can_bus nvs usb_device dispatcher stream_frame system monitor ota coredump task logger format base_component)
