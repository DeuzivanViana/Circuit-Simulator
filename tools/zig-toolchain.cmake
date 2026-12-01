# Wraps the cargo-zigbuild toolchain so CMake can still find the host's X11 headers
# (GLFW loads libX11 at runtime with dlopen, so only headers are needed).
include($ENV{ZIG_CMAKE_TOOLCHAIN})
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY BOTH)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE BOTH)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE BOTH)
set(CMAKE_LIBRARY_ARCHITECTURE x86_64-linux-gnu)
list(APPEND CMAKE_SYSTEM_LIBRARY_PATH /usr/lib/x86_64-linux-gnu)
list(APPEND CMAKE_SYSTEM_INCLUDE_PATH /usr/include)
set(X11_X11_LIB /usr/lib/x86_64-linux-gnu/libX11.a CACHE FILEPATH "X11 (headers only: GLFW dlopens libX11)")
set(X11_X11_INCLUDE_PATH /usr/include CACHE PATH "")
