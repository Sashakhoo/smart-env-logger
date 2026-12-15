# Smart Environmental Logger - OBE/IBM 5043 AES Project (ESP32-C3 + ESP RainMaker)
# RainMaker / app_network / app_insights come in through main/idf_component.yml
cmake_minimum_required(VERSION 3.16)
set(PROJECT_VER "1.0.0")      # bump this for every OTA release
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(smart_env_logger)
