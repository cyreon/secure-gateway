# C++20 Infineon HAL — type-safe wrapper over the iLLD C library
#
# Targets:
#   infineon-cpp  — INTERFACE library (headers) + CanSerial.cpp (thin bridge)
#
# Consumers link against infineon-cpp and get:
#   - All C++20 HAL headers via <infineon/cpp20/...>
#   - The CanDevice::_putc → SerialDevice bridge compiled in
#   - Transitive dependency on the iLLD C library (infineon target)

add_library(infineon-cpp STATIC CanSerial.cpp)

target_compile_features(infineon-cpp PUBLIC cxx_std_20)

# Expose headers as <infineon/cpp20/Foo.hpp>
# The include root is third-party/infineon/ so that
#   #include <infineon/cpp20/Can.hpp>
# works from any consumer.
target_include_directories(infineon-cpp
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/../..>
)

# Pull in the iLLD C library (headers + objects)
target_link_libraries(infineon-cpp PUBLIC infineon)

# Enforce embedded constraints on this translation unit
target_compile_options(infineon-cpp PRIVATE
    -fno-exceptions
    -fno-unwind-tables
    -fno-rtti
    -fno-threadsafe-statics
)
