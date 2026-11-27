# ==============================================================================
# krBMS Project-Maintained Strict C11 Warning Policy
# Applied ONLY to krBMS-authored C11 sources (never globally to third-party libs).
# Preserves strict IEEE-754 floating-point semantics (NO -ffast-math).
# ==============================================================================

add_library(kr_strict_warnings INTERFACE)

target_compile_options(kr_strict_warnings INTERFACE
    $<$<COMPILE_LANGUAGE:C>:
        -std=c11
        -Wall
        -Wextra
        -Werror
        -Wpedantic
        -Wconversion
        -Wsign-conversion
        -Wshadow
        -Wstrict-prototypes
        -Wundef
        -fno-common
        -fno-fast-math
    >
)
