# base_linkage: the six wheel linkages of the Lift Drive - Holonomic base
# (4 corner 4-bars + 2 middle 5-bars, 8 Eyou PHU-25H motors, nodes 107..114),
# with the same USB dispatcher / web console structure as STEM_V3.
cmake_minimum_required(VERSION 3.20)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)

# The shared RTPS spec (joystick HMI messages): rammp-rtps main, pinned in its own submodule
# external/rammp-rtps-main at the commit pace-hmi-fw main uses, so this board and the HMI
# share one spec. external/rammp-rtps (PEAR's branch, for pear/) is not used here.
set(RAMMP_RTPS_COMPONENTS "${CMAKE_CURRENT_LIST_DIR}/../external/rammp-rtps-main/components")
if(NOT EXISTS "${RAMMP_RTPS_COMPONENTS}/rammp_rtps_messages")
  message(FATAL_ERROR "Missing the rammp-rtps-main submodule: run git submodule update --init external/rammp-rtps-main")
endif()

set(EXTRA_COMPONENT_DIRS
  "${CMAKE_CURRENT_LIST_DIR}/../components"
  "${RAMMP_RTPS_COMPONENTS}"
)

set(
  COMPONENTS
  "main esptool_py esp_driver_twai"
  CACHE STRING
  "List of components to include"
  )

project(base_linkage)

set(CMAKE_CXX_STANDARD 23)
