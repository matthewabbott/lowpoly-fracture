add_executable(lpf_test main.c test_macros.h test_sim.h test_poly.c test_fracture.c test_world.c test_debris.c test_stress.c test_links.c test_vehicles.c test_systems.c test_rigs.c test_geom.c test_xpoly.c test_xhull.c test_cuts.c
	test_icore.c test_iworld.c test_iphys.c test_ihub.c test_iccd.c)
target_link_libraries(lpf_test PRIVATE lpf lpf_check lpf_scenes lpf_net)
target_include_directories(lpf_test PRIVATE ${PROJECT_SOURCE_DIR}/src) # tests reach into the core's internals
# scripts/ for tests that replay them: the repository, or "." for a binary run elsewhere from a directory that holds
# scripts/ (tools/remote.py's cross builds for Windows machines)
set(LPF_TEST_ROOT "${PROJECT_SOURCE_DIR}" CACHE STRING "Where lpf_test finds scripts/ at run time (a STRING: cmake makes a relative PATH absolute)")
target_compile_definitions(lpf_test PRIVATE LPF_ROOT="${LPF_TEST_ROOT}")
target_compile_definitions(lpf_test PRIVATE _CRT_SECURE_NO_WARNINGS) # fopen for the catalogue and dumps
set_target_properties(lpf_test PROPERTIES C_STANDARD 17 C_STANDARD_REQUIRED ON)
lpf_warnings(lpf_test)

add_test(NAME poly COMMAND lpf_test poly)
add_test(NAME fracture COMMAND lpf_test fracture)
add_test(NAME world COMMAND lpf_test world)
add_test(NAME debris COMMAND lpf_test debris)
add_test(NAME stress COMMAND lpf_test stress)
add_test(NAME links COMMAND lpf_test links)
add_test(NAME vehicles COMMAND lpf_test vehicles)
add_test(NAME systems COMMAND lpf_test systems)
add_test(NAME rigs COMMAND lpf_test rigs)
add_test(NAME geom COMMAND lpf_test geom)
add_test(NAME cuts COMMAND lpf_test cuts)
add_test(NAME icore COMMAND lpf_test icore)
add_test(NAME ihub COMMAND lpf_test ihub) # the hub tests, about 20 s: tools/check.py runs them in --full only
set_tests_properties(ihub PROPERTIES LABELS full)
add_test(NAME iccd COMMAND lpf_test iccd) # tunnelling and sinking (§4)
add_test(NAME catalogue COMMAND lpf_test --check-catalogue ${PROJECT_SOURCE_DIR}/docs/catalogue.md)
