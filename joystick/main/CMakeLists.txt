idf_component_register(
    SRCS "main.c" "hx711.c" "ws2812.c" "console.c" "../logic/joy_frame.c" "../logic/joy_core.c"
    INCLUDE_DIRS "." "../logic"
    REQUIRES driver esp_driver_uart esp_driver_gpio esp_driver_rmt esp_driver_usb_serial_jtag nvs_flash esp_timer vfs)
