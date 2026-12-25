# A workspace build orders the SDK before teleop through package.xml.
set(MODI_SDK_PROVIDER "AUTO" CACHE STRING "MODI SDK provider: AUTO, SOURCE, RELEASE")
set_property(CACHE MODI_SDK_PROVIDER PROPERTY STRINGS AUTO SOURCE RELEASE)
set(MODI_SDK_VERSION "0.0.11" CACHE STRING "GitHub release version of modi_sdk")
set(MODI_SDK_ROOT "" CACHE PATH "Optional extracted SDK release for offline builds")
if(POLICY CMP0144)
  cmake_policy(SET CMP0144 NEW)
endif()
string(TOUPPER "${MODI_SDK_PROVIDER}" _sdk_provider)

if(_sdk_provider STREQUAL "AUTO")
  file(GLOB _sdk_sources CONFIGURE_DEPENDS
    "${PROJECT_SOURCE_DIR}/../modi_client/modi_sdk/CMakeLists.txt"
    "${PROJECT_SOURCE_DIR}/../modi_sdk/CMakeLists.txt")
  if(_sdk_sources)
    set(_sdk_provider SOURCE)
  else()
    set(_sdk_provider RELEASE)
  endif()
endif()

if(_sdk_provider STREQUAL "SOURCE")
  find_package(modi_sdk CONFIG QUIET NO_PACKAGE_ROOT_PATH)
  if(NOT modi_sdk_FOUND OR TARGET modi_sdk::modi_sdk)
    message(FATAL_ERROR "Build the source SDK with 'colcon build --packages-up-to modi_vr_teleop' "
      "from the workspace root, or source its install/setup.bash first.")
  endif()
  message(STATUS "MODI SDK from source workspace: ${modi_sdk_DIR}")
  find_package(modi_logger REQUIRED)
  find_package(modi_error_codes REQUIRED)
  find_package(modi_system_msgs REQUIRED)
  target_include_directories(robot_driver_modi_sdk PRIVATE
    "${modi_sdk_DIR}/../../../include"
    "${modi_system_msgs_DIR}/../../../include/modi_system_msgs/dds")
  ament_target_dependencies(robot_driver_modi_sdk modi_sdk modi_system_msgs modi_error_codes)
  target_link_libraries(robot_driver_modi_sdk modi_logger::modi_logger)
elseif(_sdk_provider STREQUAL "RELEASE")
  string(TOLOWER "${CMAKE_SYSTEM_PROCESSOR}" _processor)
  if(_processor MATCHES "^(x86_64|amd64)$")
    set(_sdk_arch x86_64)
  elseif(_processor MATCHES "^(aarch64|arm64)$")
    set(_sdk_arch arm64)
  else()
    message(FATAL_ERROR "Unsupported MODI SDK target processor: ${CMAKE_SYSTEM_PROCESSOR}")
  endif()

  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  set(_resolver "${CMAKE_CURRENT_LIST_DIR}/resolve_sdk.py")
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${_resolver}")
  execute_process(
    COMMAND "${Python3_EXECUTABLE}" "${_resolver}" "${MODI_SDK_VERSION}"
            "${_sdk_arch}" "${CMAKE_CURRENT_BINARY_DIR}/_deps" "${MODI_SDK_ROOT}"
    RESULT_VARIABLE _status OUTPUT_VARIABLE _sdk_root OUTPUT_STRIP_TRAILING_WHITESPACE)
  if(NOT _status EQUAL 0)
    message(FATAL_ERROR "Cannot prepare MODI SDK ${MODI_SDK_VERSION} for ${_sdk_arch}")
  endif()
  message(STATUS "MODI SDK release ${MODI_SDK_VERSION} (${_sdk_arch}): ${_sdk_root}")
  # The release exports a standalone target, even when an ament SDK is sourced.
  set(modi_sdk_DIR "${_sdk_root}/share/modi_sdk/cmake")
  find_package(modi_sdk CONFIG REQUIRED NO_DEFAULT_PATH NO_CMAKE_FIND_ROOT_PATH)
  if(NOT TARGET modi_sdk::modi_sdk)
    message(FATAL_ERROR "MODI SDK ${MODI_SDK_VERSION} does not export the standalone modi_sdk::modi_sdk target")
  endif()
  # The ZIP also ships copies of OpenSSL, Python and ROS libraries. Keep those
  # off the node's search path and use the same libraries as rclcpp instead.
  set(_runtime "${CMAKE_CURRENT_BINARY_DIR}/sdk")
  set(_sdk_support "")
  foreach(_lib modi_sdk modi_dds modi_logger modi_rt)
    configure_file("${_sdk_root}/lib/lib${_lib}.so" "${_runtime}/lib${_lib}.so" COPYONLY)
    if(NOT _lib STREQUAL "modi_sdk")
      list(APPEND _sdk_support "${_runtime}/lib${_lib}.so")
    endif()
  endforeach()
  set_property(TARGET modi_sdk::modi_sdk PROPERTY IMPORTED_LOCATION "${_runtime}/libmodi_sdk.so")
  # Resolve all four libraries directly via RPATH. Otherwise an already sourced
  # workspace can override the SDK's transitive dependencies via LD_LIBRARY_PATH.
  target_link_libraries(robot_driver_modi_sdk modi_sdk::modi_sdk
    "-Wl,--push-state,--no-as-needed" ${_sdk_support} "-Wl,--pop-state")
  target_link_options(modi_vr_teleop_node PRIVATE "LINKER:--disable-new-dtags")
  set_property(TARGET modi_vr_teleop_node PROPERTY INSTALL_RPATH "$ORIGIN/sdk")
  install(DIRECTORY "${_runtime}/" DESTINATION lib/${PROJECT_NAME}/sdk)
else()
  message(FATAL_ERROR "MODI_SDK_PROVIDER must be AUTO, SOURCE or RELEASE")
endif()
