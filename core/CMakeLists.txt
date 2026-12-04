# SPDX-License-Identifier: MIT OR LicenseRef-CISST
# Copyright (c) 2024-2026 Johns Hopkins University

cmake_minimum_required (VERSION 3.16)
project (sawCopleyControllerCore VERSION 0.2.0)

find_package (cisst 1.5 REQUIRED)
cisst_cpack_settings (
  VENDOR "JHU"
  MAINTAINER "pkaz@jhu.edu")

add_subdirectory (components)

add_subdirectory (examples)
add_subdirectory (share)

include (CPack)
cpack_add_component (sawCopleyController)
cpack_add_component (sawCopleyController-dev
                     DEPENDS sawCopleyController)
cpack_add_component (sawCopleyController-Examples
                     DEPENDS sawCopleyController)
cpack_add_component (sawCopleyController-Share
                     DEPENDS sawCopleyController)
