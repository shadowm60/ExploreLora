cmake_minimum_required(VERSION 3.16)
# Firmware version shown on the dashboard. Bump it for each release you flash over the air.
set(PROJECT_VER "0.10.0")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(explore_lora)
