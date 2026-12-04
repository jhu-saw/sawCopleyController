#
# (C) Copyright 2016-2026 Johns Hopkins University (JHU), All Rights Reserved.
#
# --- begin cisst license - do not edit ---
#
# This software is provided "as is" under an open source license, with
# no warranty.  The complete license can be found in license.txt and
# http://www.cisst.org/cisst/license.txt.
#
# --- end cisst license ---

cmake_minimum_required (VERSION 3.16)
project (sawCopleyController VERSION 0.2.0)

# create a list of required cisst libraries
set (REQUIRED_CISST_LIBRARIES
  cisstCommon
  cisstVector
  cisstOSAbstraction
  cisstMultiTask
  cisstParameterTypes)

find_package (cisst 1.5 REQUIRED COMPONENTS ${REQUIRED_CISST_LIBRARIES})

if (NOT CISST_HAS_JSON)
  message( FATAL_ERROR "sawCopleyController requires cisst to be built with JSON" )
endif ()

# catkin/ROS paths
cisst_set_output_path ()
if (NOT LIBRARY_OUTPUT_PATH)
  set (LIBRARY_OUTPUT_PATH "${sawCopleyController_BINARY_DIR}/lib")
endif ()

set (sawCopleyController_INCLUDE_DIR
     "${sawCopleyController_SOURCE_DIR}/include"
     "${sawCopleyController_BINARY_DIR}/include")
set (sawCopleyController_HEADER_DIR "${sawCopleyController_SOURCE_DIR}/include/sawCopleyController")
set (sawCopleyController_LIBRARY_DIR "${LIBRARY_OUTPUT_PATH}")
set (sawCopleyController_LIBRARIES sawCopleyController)

# add all config files for this component
cisst_add_config_files (sawCopleyController)

# create data type using the data generator
cisst_data_generator (sawCopleyController
     "${sawCopleyController_BINARY_DIR}/include"
     "sawCopleyController/"
     code/sawCopleyControllerConfig.cdg)

set (sawCopleyController_HEADER_FILES
     "${sawCopleyController_HEADER_DIR}/mtsCopleyController.h"
     "${sawCopleyController_HEADER_DIR}/sawCopleyControllerExport.h"
     ${sawCopleyController_CISST_DG_HDRS})

set (sawCopleyController_SOURCE_FILES
     code/mtsCopleyController.cpp
     ${sawCopleyController_CISST_DG_SRCS})

add_library (
     sawCopleyController
     ${IS_SHARED}
     ${sawCopleyController_HEADER_FILES}
     ${sawCopleyController_SOURCE_FILES})

set_target_properties (
     sawCopleyController PROPERTIES
     VERSION ${sawCopleyController_VERSION}
     FOLDER "sawCopleyController")

target_include_directories (sawCopleyController PUBLIC
  $<BUILD_INTERFACE:${sawCopleyController_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${sawCopleyController_BINARY_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries (sawCopleyController PUBLIC ${cisst_LIBRARIES})

# Install target for headers and library
install (
     DIRECTORY
     "${sawCopleyController_SOURCE_DIR}/include/sawCopleyController"
     "${sawCopleyController_BINARY_DIR}/include/sawCopleyController"
     DESTINATION include
     COMPONENT sawCopleyController-dev)

install (
     TARGETS sawCopleyController
     COMPONENT sawCopleyController
     RUNTIME DESTINATION bin
     LIBRARY DESTINATION lib
     ARCHIVE DESTINATION lib)
