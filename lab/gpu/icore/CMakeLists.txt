# The integer core's contact push on the GPUs against its twin (rows.c): a project of its own, so it builds without
# the lab's generated kernels. The twin is the engine's own source (src/icore/), compiled here as C17; the kernel is
# tools/kernels.py's SPIR-V. Linux: cmake -S lab/gpu/icore -B build/icore-lab; Windows (cross-built here): add the
# xwin toolchain (cmake/windows-clangcl-xwin.cmake) and a Vulkan import library (Vulkan_INCLUDE_DIR, Vulkan_LIBRARY).
cmake_minimum_required(VERSION 3.22)
project(icore_lab LANGUAGES C)
set(CMAKE_C_STANDARD 17)
set(CMAKE_C_STANDARD_REQUIRED ON)
find_package(Vulkan REQUIRED)
set(REPO "${CMAKE_CURRENT_SOURCE_DIR}/../../..")
if(MSVC)
	add_compile_options(/clang:-ffp-contract=off)
else()
	add_compile_options(-ffp-contract=off)
endif()
add_executable(icore_rows rows.c ../src/vk_util.c "${REPO}/src/icore/contact.c" "${REPO}/src/icore/lpk.c")
target_include_directories(icore_rows PRIVATE ../src "${REPO}/src" "${REPO}/src/icore" "${REPO}/check")
target_link_libraries(icore_rows PRIVATE Vulkan::Vulkan)
target_compile_definitions(icore_rows PRIVATE _CRT_SECURE_NO_WARNINGS)
