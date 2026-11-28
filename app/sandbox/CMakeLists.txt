# lowpoly-fracture sandbox: sokol + Dear ImGui; D3D11 on Windows, GL 4.3 core on X11 (Linux)

if(NOT WIN32)
	# sokol_app on X11 with GLX. Without the dev packages the sandbox is skipped, not the build (the headless tools
	# need none of them): apt install libx11-dev libxi-dev libxcursor-dev libgl-dev
	# OpenGL::GL is GLVND's libOpenGL + libGLX when libopengl-dev is there too, else libGL (GL and GLX in one): libgl-dev
	# alone does not bring libOpenGL.so, and FindOpenGL then makes no OpenGL::OpenGL or OpenGL::GLX target.
	set(OpenGL_GL_PREFERENCE GLVND)
	find_package(OpenGL COMPONENTS GLX)
	find_package(X11)
	find_package(Threads REQUIRED)
	set(LPF_SANDBOX_MISSING)
	foreach(target OpenGL::GL X11::X11 X11::Xi X11::Xcursor)
		if(NOT TARGET ${target})
			list(APPEND LPF_SANDBOX_MISSING ${target})
		endif()
	endforeach()
	if(LPF_SANDBOX_MISSING)
		list(JOIN LPF_SANDBOX_MISSING ", " LPF_SANDBOX_MISSING)
		message(WARNING "The sandbox is skipped: no CMake target ${LPF_SANDBOX_MISSING}. It wants X11, Xi, Xcursor and "
			"GL with GLX (apt install libx11-dev libxi-dev libxcursor-dev libgl-dev), or configure with -DLPF_SANDBOX=OFF")
		return()
	endif()
endif()

set(LPF_IMGUI_DIR "${PROJECT_SOURCE_DIR}/extern/imgui")
add_library(lpf_imgui STATIC
	${LPF_IMGUI_DIR}/imgui.cpp
	${LPF_IMGUI_DIR}/imgui_draw.cpp
	${LPF_IMGUI_DIR}/imgui_tables.cpp
	${LPF_IMGUI_DIR}/imgui_widgets.cpp
)
target_include_directories(lpf_imgui SYSTEM PUBLIC ${LPF_IMGUI_DIR})
set_target_properties(lpf_imgui PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON)

set(LPF_SANDBOX_FILES
	control.cpp
	control.h
	drive.cpp
	drive.h
	main.cpp
	math3d.h
	renderer.cpp
	renderer.h
	png.cpp
	png.h
	sokol_impl.c
	imgui_impl.cpp
	shaders/scene.glsl
	shaders/generated/scene.glsl.h
)

add_executable(sandbox ${LPF_SANDBOX_FILES})
target_include_directories(sandbox PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_include_directories(sandbox SYSTEM PRIVATE ${PROJECT_SOURCE_DIR}/extern/sokol)
target_link_libraries(sandbox PRIVATE lpf lpf_scenes lpf_net lpf_imgui)
if(WIN32)
	target_link_libraries(sandbox PRIVATE d3d11 dxgi dxguid user32 gdi32 shell32 ole32)
	target_compile_definitions(sandbox PRIVATE SOKOL_D3D11 NOMINMAX _CRT_SECURE_NO_WARNINGS)
else()
	target_link_libraries(sandbox PRIVATE OpenGL::GL X11::X11 X11::Xi X11::Xcursor Threads::Threads
		${CMAKE_DL_LIBS} m)
	target_compile_definitions(sandbox PRIVATE SOKOL_GLCORE)
endif()
set_target_properties(sandbox PROPERTIES
	CXX_STANDARD 20
	CXX_STANDARD_REQUIRED ON
	C_STANDARD 17
	VS_DEBUGGER_WORKING_DIRECTORY "${PROJECT_SOURCE_DIR}"
)
set_source_files_properties(shaders/scene.glsl PROPERTIES HEADER_FILE_ONLY TRUE)
if(MSVC)
	# Windowed app that keeps main() and a console for automation output
	target_link_options(sandbox PRIVATE /SUBSYSTEM:CONSOLE)
endif()
