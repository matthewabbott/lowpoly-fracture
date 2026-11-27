# Cross toolchain: Windows x64 binaries built on Linux (x64 or ARM64) with clang-cl and lld-link, against the MSVC CRT
# and Windows SDK that xwin splats (https://github.com/Jake-Shadle/xwin). tools/remote.py drives it; by hand:
#
#   xwin --accept-license --arch x86_64 splat --output ~/.cache/xwin/splat
#   cmake -S . -B build/win-x64 -G Ninja -DCMAKE_TOOLCHAIN_FILE=cmake/windows-clangcl-xwin.cmake
#   cmake --build build/win-x64
#
# Inputs (cache variables, else the environment variable of the same name, else the default):
#   LPF_XWIN_DIR   the splat: crt/ and sdk/ (default ~/.cache/xwin/splat)
#   LPF_LLVM_BIN   a directory searched first for clang-cl, lld-link, llvm-lib, llvm-rc, llvm-mt
#                  (then PATH, then /usr/lib/llvm-*/bin). clang-cl may be missing: clang picks its driver from
#                  argv[0], so a symlink named clang-cl to clang is made in the build directory.
#
# Flags are those of the CI's windows-x64-clangcl leg (CMake's clang-cl defaults: /O2 /Ob2 /DNDEBUG in Release, the
# static CRT from CMakeLists.txt, /clang:-ffp-contract=off from there too), with the x86-64 baseline (SSE2), never
# -march or /arch: docs/determinism-rules.md.

set(CMAKE_SYSTEM_NAME Windows)
set(CMAKE_SYSTEM_VERSION 10.0)
set(CMAKE_SYSTEM_PROCESSOR AMD64)

# try_compile re-reads this file in a fresh project: hand it the inputs. The splat has no debug CRT (xwin's
# --include-debug-libs), so the compiler checks link the release one.
set(CMAKE_TRY_COMPILE_CONFIGURATION Release)
list(APPEND CMAKE_TRY_COMPILE_PLATFORM_VARIABLES LPF_XWIN_DIR LPF_LLVM_BIN)

foreach(var LPF_XWIN_DIR LPF_LLVM_BIN)
	if(NOT ${var} AND DEFINED ENV{${var}})
		set(${var} "$ENV{${var}}")
	endif()
endforeach()
if(NOT LPF_XWIN_DIR)
	set(LPF_XWIN_DIR "$ENV{HOME}/.cache/xwin/splat")
endif()
set(LPF_XWIN_DIR "${LPF_XWIN_DIR}" CACHE PATH "xwin splat directory (crt/, sdk/)")
set(LPF_LLVM_BIN "${LPF_LLVM_BIN}" CACHE PATH "Directory searched first for clang-cl, lld-link and llvm tools")

if(NOT EXISTS "${LPF_XWIN_DIR}/crt/include" OR NOT EXISTS "${LPF_XWIN_DIR}/sdk/include/um")
	message(FATAL_ERROR "LPF_XWIN_DIR=${LPF_XWIN_DIR} is not an xwin splat (crt/include, sdk/include/um). Run: "
		"xwin --accept-license --arch x86_64 splat --output ~/.cache/xwin/splat")
endif()

file(GLOB _lpf_llvm_dirs LIST_DIRECTORIES true "/usr/lib/llvm-*/bin")
list(SORT _lpf_llvm_dirs COMPARE NATURAL ORDER DESCENDING) # newest first
set(_lpf_hints ${LPF_LLVM_BIN} ${_lpf_llvm_dirs})

function(_lpf_find out)
	find_program(${out} NAMES ${ARGN} HINTS ${_lpf_hints} NO_CMAKE_FIND_ROOT_PATH)
	if(NOT ${out})
		message(FATAL_ERROR "cross toolchain: none of ${ARGN} found (LPF_LLVM_BIN, PATH, /usr/lib/llvm-*/bin)")
	endif()
endfunction()

find_program(LPF_CLANG_CL NAMES clang-cl HINTS ${_lpf_hints} NO_CMAKE_FIND_ROOT_PATH)
if(NOT LPF_CLANG_CL)
	_lpf_find(LPF_CLANG clang)
	set(LPF_CLANG_CL "${CMAKE_BINARY_DIR}/lpf-llvm/clang-cl")
	if(NOT EXISTS "${LPF_CLANG_CL}")
		file(MAKE_DIRECTORY "${CMAKE_BINARY_DIR}/lpf-llvm")
		file(REAL_PATH "${LPF_CLANG}" _lpf_clang_real)
		file(CREATE_LINK "${_lpf_clang_real}" "${LPF_CLANG_CL}" SYMBOLIC)
	endif()
endif()
_lpf_find(LPF_LLD_LINK lld-link)
_lpf_find(LPF_LLVM_LIB llvm-lib)
_lpf_find(LPF_LLVM_RC llvm-rc)
_lpf_find(LPF_LLVM_MT llvm-mt)

set(CMAKE_C_COMPILER "${LPF_CLANG_CL}")
set(CMAKE_CXX_COMPILER "${LPF_CLANG_CL}")
set(CMAKE_C_COMPILER_TARGET x86_64-pc-windows-msvc)
set(CMAKE_CXX_COMPILER_TARGET x86_64-pc-windows-msvc)
set(CMAKE_LINKER "${LPF_LLD_LINK}")
set(CMAKE_AR "${LPF_LLVM_LIB}")
set(CMAKE_RC_COMPILER "${LPF_LLVM_RC}")
set(CMAKE_MT "${LPF_LLVM_MT}")

# The CRT and SDK as system headers (-imsvc), the way clang-cl finds them under Visual Studio
set(_lpf_inc "")
foreach(dir crt/include sdk/include/ucrt sdk/include/um sdk/include/shared sdk/include/winrt)
	string(APPEND _lpf_inc " -imsvc \"${LPF_XWIN_DIR}/${dir}\"")
endforeach()
# The CRT headers check for a newer clang than 18 in C++ (yvals_core.h); C, all of the simulation, is unaffected
set(CMAKE_C_FLAGS_INIT "${_lpf_inc}")
set(CMAKE_CXX_FLAGS_INIT "${_lpf_inc} -D_ALLOW_COMPILER_AND_STL_VERSION_MISMATCH")

set(_lpf_lib "")
foreach(dir crt/lib/x86_64 sdk/lib/um/x86_64 sdk/lib/ucrt/x86_64)
	string(APPEND _lpf_lib " /libpath:\"${LPF_XWIN_DIR}/${dir}\"")
endforeach()
foreach(kind EXE SHARED MODULE)
	set(CMAKE_${kind}_LINKER_FLAGS_INIT "${_lpf_lib}")
endforeach()

set(CMAKE_FIND_ROOT_PATH "${LPF_XWIN_DIR}")
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
