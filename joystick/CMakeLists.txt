# ESP32-C3 joystick firmware (ESP-IDF >= 5.3). Build: . ~/esp/esp-idf-v5.4.1/export.sh; idf.py build
cmake_minimum_required(VERSION 3.16)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(wc_joystick)
