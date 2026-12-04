add_library(lpf_core OBJECT
	blow.c
	command.c
	core.c
	cut.c
	core.h
	debris.c
	facet.c
	facet.h
	fracture.c
	fracture.h
	gait.c
	geom.c
	geom.h
	hash.c
	impact.c
	int128.h
	lab.c
	link.c
	lpmath.c
	phys.c
	phys.h
	phys_int.c
	phys_table.h
	poly.c
	poly.h
	rig.c
	session.c
	solve.c
	solve.h
	split.c
	step.c
	stress.c
	supply.c
	tasks.c
	tasks.h
	units.c
	wheel.c
	whull.c
	whull.h
	iworld.c
	iworld.h
	world.c
	world.h
	xhull.c
	xhull.h
	xmerge.c
	xmerge.h
	xpattern.c
	xpattern.h
	xpoly.c
	xpoly.h
	xvoronoi.c
	xvoronoi.h
	../include/lpf/lpf.h
	../include/lpf/lpmath.h
	../include/lpf/lplab.h
)

target_include_directories(lpf_core
	PUBLIC ${PROJECT_SOURCE_DIR}/include
	PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}
)
find_package(Threads REQUIRED) # tasks.c uses pthreads off Windows
target_link_libraries(lpf_core PUBLIC Threads::Threads)
set_target_properties(lpf_core PROPERTIES C_STANDARD 17 C_STANDARD_REQUIRED ON)
lpf_warnings(lpf_core)

# The physics backend is the only source that sees Box3D's headers: the core above never links Box3D, so a Box3D
# include anywhere but phys_box3d.c fails to compile (milestone 8's seam), and lpf passes Box3D on for linking only.
# A relative path would get round that, so every configure (CI configures afresh) also scans our sources for one.
file(GLOB lpf_seam_sources
	${PROJECT_SOURCE_DIR}/src/*.[ch] ${PROJECT_SOURCE_DIR}/include/lpf/*.h ${PROJECT_SOURCE_DIR}/scenes/*.[ch]
	${PROJECT_SOURCE_DIR}/test/*.[ch] ${PROJECT_SOURCE_DIR}/bench/*.c ${PROJECT_SOURCE_DIR}/check/*.[ch]
	${PROJECT_SOURCE_DIR}/app/sandbox/*.cpp
	${PROJECT_SOURCE_DIR}/app/sandbox/*.h)
foreach(source ${lpf_seam_sources})
	if(NOT source MATCHES "phys_box3d[.]c$")
		file(STRINGS ${source} box3dIncludes REGEX "#[ \t]*include[ \t]*[<\"][^>\"]*box3d")
		if(box3dIncludes)
			message(FATAL_ERROR "${source} includes Box3D; only src/phys_box3d.c may (the rest goes through src/phys.h)")
		endif()
	endif()
endforeach()

# The backend's extra (phys_extra.h: Box3D's GJK distance) is for tests and the weld census: the engine, the scenes and
# the apps decide their welds without it (milestone 11a's C8).
file(GLOB_RECURSE lpf_extra_sources
	${PROJECT_SOURCE_DIR}/src/*.[ch] ${PROJECT_SOURCE_DIR}/include/lpf/*.h ${PROJECT_SOURCE_DIR}/scenes/*.[ch]
	${PROJECT_SOURCE_DIR}/app/*.c ${PROJECT_SOURCE_DIR}/app/*.cpp ${PROJECT_SOURCE_DIR}/app/*.h)
foreach(source ${lpf_extra_sources})
	if(NOT source MATCHES "phys_box3d[.]c$")
		file(STRINGS ${source} extraIncludes REGEX "#[ \t]*include[ \t]*[<\"][^>\"]*phys_extra")
		if(extraIncludes)
			message(FATAL_ERROR "${source} includes phys_extra.h; only tests and the bench may (src/phys_extra.h)")
		endif()
	endif()
endforeach()

add_library(lpf_box3d OBJECT phys_box3d.c)
target_include_directories(lpf_box3d PRIVATE ${PROJECT_SOURCE_DIR}/include ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(lpf_box3d PRIVATE box3d)
set_target_properties(lpf_box3d PROPERTIES C_STANDARD 17 C_STANDARD_REQUIRED ON)
lpf_warnings(lpf_box3d)

# The integer core (milestone 12): kernels in the C/Slang subset (icore/lpk.h), which the compilers check (R8): the
# conversion warnings are errors on every leg whatever LPF_WARNINGS_AS_ERRORS says, and a C++20 build of every kernel
# on lpk_check.hpp's classes (compile only, never linked) rejects the operators the subset forbids. slangc builds the
# same files to SPIR-V on the Spark only (tools/kernels.py).
set(lpf_icore_kernels icore/contact.c icore/narrow.c icore/joint.c icore/query.c)
add_library(lpf_icore OBJECT icore/lpk.c icore/lpk.h icore/lpnum.h icore/contact.h icore/joint.h icore/narrow.h
	icore/query.h ${lpf_icore_kernels})
set_target_properties(lpf_icore PROPERTIES C_STANDARD 17 C_STANDARD_REQUIRED ON)
lpf_warnings(lpf_icore)
if(MSVC AND NOT CMAKE_C_COMPILER_ID MATCHES "Clang")
	# conversions that lose data, signed/unsigned mismatches, unary minus on an unsigned value
	target_compile_options(lpf_icore PRIVATE /we4244 /we4245 /we4267 /we4018 /we4389 /we4146)
else()
	target_compile_options(lpf_icore PRIVATE -Wconversion -Wsign-conversion -Werror=conversion -Werror=sign-conversion)
endif()
set(lpf_icore_check_sources)
foreach(kernel ${lpf_icore_kernels})
	get_filename_component(name ${kernel} NAME_WE)
	set(check ${CMAKE_CURRENT_BINARY_DIR}/icore_check/${name}.cpp)
	file(CONFIGURE OUTPUT ${check} CONTENT "#define LPK_CHECK\n#include \"${CMAKE_CURRENT_SOURCE_DIR}/${kernel}\"\n")
	list(APPEND lpf_icore_check_sources ${check})
endforeach()
add_library(lpf_icore_check OBJECT ${lpf_icore_check_sources})
target_include_directories(lpf_icore_check PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/icore)
set_target_properties(lpf_icore_check PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON)
lpf_warnings(lpf_icore_check)

add_library(lpf STATIC $<TARGET_OBJECTS:lpf_core> $<TARGET_OBJECTS:lpf_box3d> $<TARGET_OBJECTS:lpf_icore>)
target_include_directories(lpf PUBLIC ${PROJECT_SOURCE_DIR}/include)
target_link_libraries(lpf PRIVATE box3d PUBLIC Threads::Threads)
