cmake_minimum_required(VERSION 3.16)
project(Elad-FdmS3 VERSION 0.3.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBUSB REQUIRED IMPORTED_TARGET libusb-1.0)
find_package(Threads REQUIRED)
find_package(SoapySDR "0.7.0" REQUIRED)

set(ELADS3_FW_DIR "${CMAKE_INSTALL_PREFIX}/share/elads3/firmware")
add_compile_definitions(ELADS3_FIRMWARE_DIR="${ELADS3_FW_DIR}")

# 1. Low-level hardware library: libelads3
add_library(elads3 SHARED
    libelads3/src/elads3_device.cpp
    libelads3/src/elads3_dcm.cpp
    libelads3/src/elads3_frontend.cpp
    libelads3/src/elads3_stream.cpp
)
set_target_properties(elads3 PROPERTIES
    VERSION ${PROJECT_VERSION}
    SOVERSION 0
)
target_include_directories(elads3
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/libelads3/include>
        $<INSTALL_INTERFACE:include>
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/libelads3/src
)
target_link_libraries(elads3 PUBLIC PkgConfig::LIBUSB Threads::Threads)

# Standalone CLI diagnostic tool
add_executable(elads3_cli
    libelads3/src/elads3_cli.cpp
)
target_link_libraries(elads3_cli PRIVATE elads3)

# 2. SoapySDR driver module: libelads3Support.so (0.3.0)
SOAPY_SDR_MODULE_UTIL(
    TARGET elads3Support
    SOURCES
        SoapyEladS3/Registration.cpp
        SoapyEladS3/Settings.cpp
        SoapyEladS3/Streaming.cpp
    LIBRARIES
        elads3
    VERSION ${PROJECT_VERSION}
)

# Installation rules
install(TARGETS elads3 elads3_cli
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
)
install(FILES libelads3/include/elads3.hpp DESTINATION include)
install(FILES
            firmware/fx3_segments.txt
            firmware/fdms3_fpga_192k.bin
            firmware/fdms3_fpga_3072k.bin
            firmware/fdms3_fpga_6144k.bin
            firmware/fdms3_fpga_12288k.bin
            firmware/fdms3_fpga_24576k.bin
            DESTINATION share/elads3/firmware
)
install(FILES config/preselectors.conf config/preselectors.conf.example DESTINATION /etc/elads3)
install(FILES udev/99-elad-fdms3.rules
    DESTINATION /etc/udev/rules.d
)

# Uninstall target (reads install_manifest.txt and cleans up empty firmware dir)
if(NOT TARGET uninstall)
    file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/cmake_uninstall.cmake"
"if(NOT EXISTS \"${CMAKE_CURRENT_BINARY_DIR}/install_manifest.txt\")
    message(FATAL_ERROR \"Cannot find install manifest: ${CMAKE_CURRENT_BINARY_DIR}/install_manifest.txt\")
endif()

file(READ \"${CMAKE_CURRENT_BINARY_DIR}/install_manifest.txt\" files)
string(REGEX REPLACE \"\\n\" \";\" files \"\${files}\")
foreach(file \${files})
    message(STATUS \"Uninstalling \$ENV{DESTDIR}\${file}\")
    if(IS_SYMLINK \"\$ENV{DESTDIR}\${file}\" OR EXISTS \"\$ENV{DESTDIR}\${file}\")
        execute_process(
            COMMAND \"${CMAKE_COMMAND}\" -E remove \"\$ENV{DESTDIR}\${file}\"
            OUTPUT_VARIABLE rm_out
            RESULT_VARIABLE rm_retval
        )
        if(NOT \"\${rm_retval}\" STREQUAL 0)
            message(FATAL_ERROR \"Problem when removing \$ENV{DESTDIR}\${file}\")
        endif()
    else()
        message(STATUS \"File \$ENV{DESTDIR}\${file} does not exist.\")
    endif()
endforeach()

if(EXISTS \"\$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/elads3\")
    message(STATUS \"Removing directory \$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/elads3\")
    execute_process(
        COMMAND \"${CMAKE_COMMAND}\" -E remove_directory \"\$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/elads3\"
    )
endif()
")

    add_custom_target(uninstall
        COMMAND ${CMAKE_COMMAND} -P ${CMAKE_CURRENT_BINARY_DIR}/cmake_uninstall.cmake
        COMMENT "Uninstalling project files and directories..."
    )
endif()
