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

# Every kernel family on the GPUs against the core on real scenes (families.c, through lpIw_labHook): it includes
# iworld.c and links the engine, built here from the repository's own CMake (only what it links: EXCLUDE_FROM_ALL)
set(LPF_SANDBOX OFF CACHE BOOL "" FORCE)
set(LPF_BENCH OFF CACHE BOOL "" FORCE)
set(LPF_TESTS ON CACHE BOOL "" FORCE) # lpf_check
add_subdirectory("${REPO}" lpf EXCLUDE_FROM_ALL)
add_executable(icore_families families.c deck.c select64.c "${REPO}/bench/iscene.c" ../src/vk_util.c)
target_include_directories(icore_families PRIVATE ../src "${REPO}/src" "${REPO}/src/icore" "${REPO}/check"
	"${REPO}/test" "${REPO}/bench")
target_link_libraries(icore_families PRIVATE lpf_check Vulkan::Vulkan)
target_compile_definitions(icore_families PRIVATE _CRT_SECURE_NO_WARNINGS)
# The select64 probe's kernel (select64.h), beside the executable; without slangc the probe does not run (nothing
# excused)
find_program(LAB_SLANGC slangc HINTS "${REPO}/tools/bin/slang-2026.23/bin")
if(LAB_SLANGC)
	add_custom_command(OUTPUT "${CMAKE_BINARY_DIR}/select64.spv" DEPENDS select64.slang
		COMMAND "${LAB_SLANGC}" "${CMAKE_CURRENT_SOURCE_DIR}/select64.slang" -target spirv -profile spirv_1_5 -entry main
			-stage compute -o "${CMAKE_BINARY_DIR}/select64.spv")
	add_custom_target(select64_spv ALL DEPENDS "${CMAKE_BINARY_DIR}/select64.spv")
else()
	message(WARNING "no slangc (tools/kernels.py fetches it into tools/bin): the select64 probe will not run")
endif()
