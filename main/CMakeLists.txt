idf_component_register(
    SRCS "main.cpp" "board.cpp" "gfx2d.cpp" "imu.cpp" "gps.cpp" "camera.cpp" "pip.cpp" "scenes.cpp" "ui.cpp"
         "robot/pca9685.cpp" "robot/motors.cpp" "robot/battery.cpp" "robot/drive.cpp"
         "robot/vision.cpp" "robot/nav.cpp" "robot/brain.cpp" "robot/net.cpp" "robot/selftest.cpp"
    INCLUDE_DIRS "." "robot"
    REQUIRES esp_lcd esp_driver_spi esp_driver_gpio esp_driver_ledc esp_driver_i2c
             esp_driver_uart esp_timer nvs_flash esp_adc esp_wifi esp_netif esp_event
             esp_http_server lwip
    EMBED_TXTFILES "web/index.html")

# The software rasterizer and animation code are float-heavy inner loops.
target_compile_options(${COMPONENT_LIB} PRIVATE -O2 -ffast-math -Wno-missing-field-initializers)
