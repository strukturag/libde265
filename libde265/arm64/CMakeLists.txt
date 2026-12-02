# NEON is part of the AArch64 base architecture, so these need no extra
# compiler flags and no runtime check.
add_library(arm64 OBJECT
  arm64.cc arm64.h
  transform-neon.cc transform-neon.h
)

set(ARM64_OBJECTS $<TARGET_OBJECTS:arm64> PARENT_SCOPE)
