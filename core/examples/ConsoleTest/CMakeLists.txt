#
# (C) Copyright 2024-2026 Johns Hopkins University (JHU), All Rights Reserved.
#
# --- begin cisst license - do not edit ---
#
# This software is provided "as is" under an open source license, with
# no warranty.  The complete license can be found in license.txt and
# http://www.cisst.org/cisst/license.txt.
#
# --- end cisst license ---

cmake_minimum_required (VERSION 3.16)
project (sawCopleyConsole VERSION 2.1.0)

# List cisst libraries needed
set (REQUIRED_CISST_LIBRARIES
  cisstCommon
  cisstVector
  cisstOSAbstraction
  cisstMultiTask
  cisstParameterTypes)

# find cisst and make sure the required libraries have been compiled
find_package (cisst 1.5 REQUIRED COMPONENTS ${REQUIRED_CISST_LIBRARIES})

# catkin/ROS paths
cisst_set_output_path ()

add_executable (sawCopleyConsole main.cpp)
if (TARGET sawCopleyController)
  target_link_libraries (sawCopleyConsole PRIVATE sawCopleyController)
else ()
  find_package (sawCopleyController REQUIRED)
  target_include_directories (sawCopleyConsole PRIVATE ${sawCopleyController_INCLUDE_DIR})
  target_link_directories (sawCopleyConsole PRIVATE ${sawCopleyController_LIBRARY_DIR})
  target_link_libraries (sawCopleyConsole PRIVATE ${sawCopleyController_LIBRARIES} ${cisst_LIBRARIES})
endif ()

set_target_properties (sawCopleyConsole PROPERTIES FOLDER "sawCopleyController")
install (TARGETS sawCopleyConsole
  COMPONENT sawCopleyController-Examples
  RUNTIME DESTINATION bin)
