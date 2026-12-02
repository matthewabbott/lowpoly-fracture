# The fracture checks (fcheck.h: job snapshots and the validators of "fractures exactly"), the grower (grower.h),
# the weld census (wcensus.h) and the integer core's battery, contact rows and twin worlds (battery.h, icrows.h,
# ictwin.h: the core's world beside Box3D's), for the tests and the bench.
# Not part of the engine: lpf does not link it, and src/, scenes/ and app/ do not have this directory to include from.
add_library(lpf_check STATIC battery.c battery.h fcheck.c fcheck.h grower.c grower.h icrows.h ictwin.c ictwin.h
	wcensus.c wcensus.h)
target_include_directories(lpf_check PUBLIC ${CMAKE_CURRENT_SOURCE_DIR} PRIVATE ${PROJECT_SOURCE_DIR}/src)
target_link_libraries(lpf_check PUBLIC lpf)
set_target_properties(lpf_check PROPERTIES C_STANDARD 17 C_STANDARD_REQUIRED ON)
lpf_warnings(lpf_check)
