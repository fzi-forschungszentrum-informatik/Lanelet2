set(MRT_PKG_VERSION 4.0.0)
# Modify only if you know what you are doing!
cmake_minimum_required(VERSION 3.5.1)
project(lanelet2_projection)

if(WIN32 AND MSVC)
  set(CMAKE_WINDOWS_EXPORT_ALL_SYMBOLS ON)
endif()

###################
## Find packages ##
###################
find_package(mrt_cmake_modules REQUIRED)
if(WIN32 AND ROS_VERSION EQUAL 1)
  set(MRT_CMAKE_ENV ${CATKIN_ENV})
endif()
include(UseMrtStdCompilerFlags)
include(GatherDeps)

# You can add a custom.cmake in order to add special handling for this package. E.g. you can do:
# list(REMOVE_ITEM DEPENDEND_PACKAGES <package name 1> <package name 2> ...)
# To remove libs which cannot be found automatically. You can also "find_package" other, custom dependencies there.
# You can also set PROJECT_INSTALL_FILES to install files that are not installed by default.
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/custom.cmake")
    include("${CMAKE_CURRENT_SOURCE_DIR}/custom.cmake")
endif()

find_package(AutoDeps REQUIRED COMPONENTS ${DEPENDEND_PACKAGES})

# MRT's FindGeographicLib module provides include directories but no version.
set(geographiclib_version "${GeographicLib_VERSION}")
if(NOT geographiclib_version)
    foreach(include_dir IN LISTS GeographicLib_INCLUDE_DIRS)
        set(config_header "${include_dir}/GeographicLib/Config.h")
        if(EXISTS "${config_header}")
            file(STRINGS "${config_header}" version_definition REGEX "^#define GEOGRAPHICLIB_VERSION_STRING ")
            string(REGEX MATCH "[0-9]+(\\.[0-9]+)+" geographiclib_version "${version_definition}")
            break()
        endif()
    endforeach()
endif()

mrt_parse_package_xml()

########################
## Add python modules ##
########################
# This adds a python module if located under src/{PROJECT_NAME)
mrt_python_module_setup()

mrt_glob_files(PROJECT_PYTHON_SOURCE_FILES_SRC "python_api/*.cpp")
if (PROJECT_PYTHON_SOURCE_FILES_SRC)
    # Add a cpp-python api library. Make sure there are no name collisions with python modules in this project
    mrt_add_python_api( ${PROJECT_NAME}
        FILES ${PROJECT_PYTHON_SOURCE_FILES_SRC}
        )
endif()

############################
## Read source code files ##
############################
mrt_glob_files_recurse(PROJECT_HEADER_FILES_INC "include/*.h" "include/*.hpp" "include/*.cuh")
mrt_glob_files(PROJECT_SOURCE_FILES_INC "src/*.h" "src/*.hpp" "src/*.cuh")
mrt_glob_files(PROJECT_SOURCE_FILES_SRC "src/*.cpp" "src/*.cu")

###########
## Build ##
###########
# Declare a cpp library
mrt_add_library(${PROJECT_NAME}
    INCLUDES ${PROJECT_HEADER_FILES_INC} ${PROJECT_SOURCE_FILES_INC}
    SOURCES ${PROJECT_SOURCE_FILES_SRC}
    )
if(geographiclib_version AND NOT geographiclib_version VERSION_LESS "2.6")
    if(CMAKE_VERSION VERSION_LESS "3.8")
        message(FATAL_ERROR "GeographicLib 2.6 or newer requires C++17 and CMake 3.8 or newer for lanelet2_projection.")
    endif()
    # LocalCartesian.h exposes GeographicLib headers to consumers.
    target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
endif()

#############
## Install ##
#############
# Install all targets, headers by default and scripts and other files if specified (folders or files).
# This command also exports libraries and config files for dependent packages and this supersedes catkin_package.
mrt_install(PROGRAMS scripts FILES res data ${PROJECT_INSTALL_FILES})

#############
## Testing ##
#############
# Add test targets for cpp and python tests
if (CATKIN_ENABLE_TESTING AND NOT CATKIN_SKIP_TESTING)
    mrt_add_tests(test)
    mrt_add_nosetests(test)
endif()
