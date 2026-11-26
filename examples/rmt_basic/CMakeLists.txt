# Minimal example project for the OpenTherm RMT component.
cmake_minimum_required(VERSION 3.16)

# The component is the repository root. In a real application it is added with
# `idf.py add-dependency` instead of this line.
list(APPEND EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../..")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(opentherm_rmt_basic)