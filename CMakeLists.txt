# TWSBR-Replay: U10 stages 2 and 3 (proposal 3.7). Replays recordings from the microSD card
# through the shift and delta predictors in single precision. Motors are never driven.
cmake_minimum_required(VERSION 3.22)
set(PROJECT_VER "0.1.0")

# Pins, safe outputs and SD mounting come from the identification project (one definition only)
set(EXTRA_COMPONENT_DIRS
    "${CMAKE_CURRENT_LIST_DIR}/../TWSBR-Identification/components/twsbr_platform"
    "${CMAKE_CURRENT_LIST_DIR}/../TWSBR-Identification/components/twsbr_logger")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
idf_build_set_property(MINIMAL_BUILD ON)
project(TWSBR-Replay)
