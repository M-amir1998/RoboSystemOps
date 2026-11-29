# ESP-IDF project for the ESP32-S3 target (pinned toolchain: ESP-IDF v6.1.1).
# Status: IMPLEMENTED_NOT_RUN - no ESP-IDF toolchain was installed on the development host, so
# this has never been compiled. Build: `idf.py set-target esp32s3 && idf.py build`.
# Never flash automatically; follow docs/hardware/bringup.md.
cmake_minimum_required(VERSION 3.22)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(rso_esp32)
