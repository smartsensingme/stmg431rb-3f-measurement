cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(digital_control_pr)

target_sources(app PRIVATE src/main.c)
target_sources(app PRIVATE src/app_control.c)
target_include_directories(app PRIVATE src)
