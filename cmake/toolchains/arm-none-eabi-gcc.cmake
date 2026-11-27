# ==============================================================================
# krBMS ARM Cortex-M4F Toolchain File (STM32G473RET6)
# Resolves arm-none-eabi-gcc from KRBMS_ARM_TOOLCHAIN_DIR, ENV{KRBMS_ARM_TOOLCHAIN_DIR}, or PATH.
# ==============================================================================

set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

if(DEFINED KRBMS_ARM_TOOLCHAIN_DIR AND NOT "${KRBMS_ARM_TOOLCHAIN_DIR}" STREQUAL "")
    set(_KR_TC_DIR "${KRBMS_ARM_TOOLCHAIN_DIR}")
elseif(DEFINED ENV{KRBMS_ARM_TOOLCHAIN_DIR} AND NOT "$ENV{KRBMS_ARM_TOOLCHAIN_DIR}" STREQUAL "")
    set(_KR_TC_DIR "$ENV{KRBMS_ARM_TOOLCHAIN_DIR}")
else()
    set(_KR_TC_DIR "")
endif()

set(_KR_HINT_LIST "")
if(NOT "${_KR_TC_DIR}" STREQUAL "")
    list(APPEND _KR_HINT_LIST "${_KR_TC_DIR}")
endif()

find_program(ARM_GCC_EXECUTABLE
    NAMES arm-none-eabi-gcc arm-none-eabi-gcc.exe
    HINTS ${_KR_HINT_LIST}
    NO_CMAKE_FIND_ROOT_PATH
)

if(NOT ARM_GCC_EXECUTABLE)
    message(FATAL_ERROR
        "arm-none-eabi-gcc not found. Install ARM GNU Toolchain on PATH or set "
        "KRBMS_ARM_TOOLCHAIN_DIR (CMake cache or environment variable) to its bin/ directory."
    )
endif()

get_filename_component(KRBMS_RESOLVED_ARM_TOOLCHAIN_DIR "${ARM_GCC_EXECUTABLE}" DIRECTORY)

find_program(ARM_OBJCOPY_EXECUTABLE
    NAMES arm-none-eabi-objcopy arm-none-eabi-objcopy.exe
    HINTS "${KRBMS_RESOLVED_ARM_TOOLCHAIN_DIR}"
    NO_CMAKE_FIND_ROOT_PATH
)
find_program(ARM_OBJDUMP_EXECUTABLE
    NAMES arm-none-eabi-objdump arm-none-eabi-objdump.exe
    HINTS "${KRBMS_RESOLVED_ARM_TOOLCHAIN_DIR}"
    NO_CMAKE_FIND_ROOT_PATH
)
find_program(ARM_SIZE_EXECUTABLE
    NAMES arm-none-eabi-size arm-none-eabi-size.exe
    HINTS "${KRBMS_RESOLVED_ARM_TOOLCHAIN_DIR}"
    NO_CMAKE_FIND_ROOT_PATH
)
find_program(ARM_READELF_EXECUTABLE
    NAMES arm-none-eabi-readelf arm-none-eabi-readelf.exe
    HINTS "${KRBMS_RESOLVED_ARM_TOOLCHAIN_DIR}"
    NO_CMAKE_FIND_ROOT_PATH
)
find_program(ARM_GDB_EXECUTABLE
    NAMES arm-none-eabi-gdb arm-none-eabi-gdb.exe
    HINTS "${KRBMS_RESOLVED_ARM_TOOLCHAIN_DIR}"
    NO_CMAKE_FIND_ROOT_PATH
)

set(CMAKE_C_COMPILER "${ARM_GCC_EXECUTABLE}")
set(CMAKE_ASM_COMPILER "${ARM_GCC_EXECUTABLE}")
set(CMAKE_AR "${KRBMS_RESOLVED_ARM_TOOLCHAIN_DIR}/arm-none-eabi-ar" CACHE FILEPATH "" FORCE)
if(WIN32 AND EXISTS "${KRBMS_RESOLVED_ARM_TOOLCHAIN_DIR}/arm-none-eabi-ar.exe")
    set(CMAKE_AR "${KRBMS_RESOLVED_ARM_TOOLCHAIN_DIR}/arm-none-eabi-ar.exe" CACHE FILEPATH "" FORCE)
endif()

set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)
