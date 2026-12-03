# node-cmake requires CMake 3.1 features; for the osrm project we only
# require CMake 2.8.11 so that we can build e.g. on Trusty by default.
cmake_minimum_required(VERSION 3.1)

message(STATUS "Building node_osrm")

set(BINDING_DIR "${PROJECT_SOURCE_DIR}/lib/binding")

list(APPEND CMAKE_MODULE_PATH "${PROJECT_SOURCE_DIR}/node_modules/node-cmake")

include(NodeJS)
nodejs_init()

message(STATUS "Configuring node_osrm bindings for NodeJs ${NODEJS_VERSION}")

add_nodejs_module(node_osrm node_osrm.cpp)

# The V8 headers of Node.js >= 23 refuse to compile below C++20
# (v8config.h: `#error "C++20 or later required."`). Older Node.js versions
# keep the C++17 setting the rest of OSRM 5.27 is built with, so the build for
# them is unchanged. NODEJS_VERSION looks like "v24.1.0".
string(REGEX MATCH "[0-9]+" NODE_OSRM_NODEJS_MAJOR "${NODEJS_VERSION}")
if(NODE_OSRM_NODEJS_MAJOR AND NODE_OSRM_NODEJS_MAJOR GREATER 22)
  set(NODE_OSRM_CXX_STANDARD 20)
else()
  set(NODE_OSRM_CXX_STANDARD 17)
endif()
message(STATUS "Building node_osrm as C++${NODE_OSRM_CXX_STANDARD}")
set_target_properties(node_osrm PROPERTIES CXX_STANDARD ${NODE_OSRM_CXX_STANDARD})

if(NODE_OSRM_CXX_STANDARD EQUAL 20)
  # Only node_osrm.cpp is compiled as C++20; libosrm stays C++17.
  set_target_properties(node_osrm PROPERTIES
    CXX_STANDARD_REQUIRED TRUE
    CXX_EXTENSIONS OFF)
  if(NOT MSVC)
    # The top-level CMakeLists.txt appends -std=c++17 to CMAKE_CXX_FLAGS and the
    # last -std on the command line wins. Target options come after
    # CMAKE_CXX_FLAGS, so repeat the standard here rather than rely on where
    # CMake places the flag it derives from CXX_STANDARD.
    target_compile_options(node_osrm PRIVATE -std=c++20)

    # cmake/warnings.cmake turns every warning into an error. Compiled as C++20,
    # the OSRM 5.27 headers this file includes raise deprecation warnings that
    # do not exist in C++17 (std::is_pod, std::result_of, reversed comparison
    # operators). Keep them visible, but do not fail this one translation unit.
    target_compile_options(node_osrm PRIVATE -Wno-error)
  endif()

  # Node.js, V8 and nan headers are third-party code. With Node.js 24 they warn
  # about their own use of deprecated API (nan.h calls node::Encode), which
  # must not be judged by OSRM's warning flags.
  target_include_directories(node_osrm SYSTEM PRIVATE ${NODEJS_INCLUDE_DIRS})

  # libc++ removes std::result_of in C++20 unless asked to keep it;
  # third_party/variant still uses it. No effect with libstdc++.
  target_compile_definitions(node_osrm PRIVATE _LIBCPP_ENABLE_CXX20_REMOVED_TYPE_TRAITS)
endif()
# TODO: we disable clang-tidy for this target, because it causes errors in third-party NodeJs related headers
set_target_properties(node_osrm PROPERTIES CXX_CLANG_TIDY "")
# TODO: we turn off some warnings for this target, because it causes errors in third-party NodeJs related headers
target_no_warning(node_osrm suggest-destructor-override)
target_no_warning(node_osrm suggest-override)

target_link_libraries(node_osrm osrm)

# node_osrm artifacts in ${BINDING_DIR} to depend targets on
set(ARTIFACTS "")

set(OSRM_BINARIES osrm-extract osrm-contract osrm-routed osrm-datastore osrm-components osrm-partition osrm-customize)
foreach(binary ${OSRM_BINARIES})
  add_custom_command(OUTPUT ${BINDING_DIR}/${binary}
                     COMMAND ${CMAKE_COMMAND} -E copy $<TARGET_FILE:${binary}> ${BINDING_DIR}
                     DEPENDS ${binary} ${BINDING_DIR})
  list(APPEND ARTIFACTS "${BINDING_DIR}/${binary}")
endforeach(binary)

# For Conan-enabled builds we copy over tbb's shared objects for packaging.
# TODO: consider using statically linked tbb library (for node_osrm only!)
if (ENABLE_CONAN)
  foreach(libpath ${CONAN_LIB_DIRS_ONETBB})
    file(GLOB TBBGlob ${libpath}/*.*)
    foreach(filepath ${TBBGlob})
      get_filename_component(filename ${filepath} NAME)
      add_custom_command(OUTPUT "${BINDING_DIR}/${filename}"
                         COMMAND ${CMAKE_COMMAND} -E copy ${filepath} ${BINDING_DIR}
                         DEPENDS ${filepath} ${BINDING_DIR})
      list(APPEND ARTIFACTS "${BINDING_DIR}/${filename}")
    endforeach()
  endforeach()
endif()


add_custom_command(OUTPUT ${BINDING_DIR}/node_osrm.node
                   COMMAND ${CMAKE_COMMAND} -E copy $<TARGET_FILE:node_osrm> ${BINDING_DIR}
                   DEPENDS node_osrm ${BINDING_DIR})
list(APPEND ARTIFACTS "${BINDING_DIR}/node_osrm.node")


message(STATUS "node_osrm artifacts will be copied to: ${BINDING_DIR}")
add_custom_target(copy_artifacts ALL DEPENDS ${ARTIFACTS})
