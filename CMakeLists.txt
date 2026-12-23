# The following lines of boilerplate have to be in your project's
# CMakeLists in this exact order for cmake to work correctly
cmake_minimum_required(VERSION 3.5)


#set(PROJECT_PREF "wican-fw")
#set(PROJECT_VER "v298_hv300")
#set(PROJECT_VER "v155_hv210")

set(PROJECT_PREF "wican-fw-usb")
set(PROJECT_VER "v311_hv150")

set(PROJECT_VERU ${PROJECT_VER})
set(PROJECT_BIN "${PROJECT_PREF}_${PROJECT_VERU}")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project("${PROJECT_BIN}")

# ESP-IDF 5.5 signs with one key and saves bootloader-unsigned.bin.
if(CONFIG_WICAN_BOOTLOADER_BACKUP_KEY)
    include(ExternalProject)
    idf_build_get_property(wican_python PYTHON)
    get_filename_component(wican_primary "${CONFIG_SECURE_BOOT_SIGNING_KEY}" ABSOLUTE)
    get_filename_component(wican_backup "${CONFIG_WICAN_BOOTLOADER_BACKUP_KEY}" ABSOLUTE)
    ExternalProject_Add_Step(bootloader wican_sign
        DEPENDEES build
        DEPENDERS install
        ALWAYS 1
        COMMAND "${wican_python}" "${CMAKE_CURRENT_SOURCE_DIR}/tools/sign_bootloader.py"
                "${CMAKE_BINARY_DIR}/bootloader" "${wican_primary}" "${wican_backup}"
        COMMENT "Signing WiCan bootloader with both RSA-3072 keys")
endif()
