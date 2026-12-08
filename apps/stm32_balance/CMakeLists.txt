cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(stm32_balance)
target_sources(app PRIVATE src/main.c src/imu.c src/kf.c src/control.c src/hw.c src/link.c)
