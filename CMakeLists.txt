cmake_minimum_required(VERSION 3.16)
project(PhysicsSandbox LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Threads REQUIRED)
add_library(physics STATIC Shapes.cpp Collisions.cpp PhysicsToolbox.cpp ThreadManager.cpp SpatialGrid.cpp)
target_link_libraries(physics PUBLIC Threads::Threads)
target_include_directories(physics PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
add_library(camera STATIC Camera2D.cpp)
target_include_directories(camera PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

include(CTest)
if(BUILD_TESTING)
    add_executable(sandbox_tests tests/sandbox_tests.cpp)
    target_link_libraries(sandbox_tests PRIVATE physics camera)
    add_test(NAME sandbox_tests COMMAND sandbox_tests)
    add_executable(thread_tests tests/thread_tests.cpp)
    target_link_libraries(thread_tests PRIVATE physics)
    add_test(NAME thread_tests COMMAND thread_tests)
endif()

add_executable(physics_benchmark tests/benchmark.cpp)
target_link_libraries(physics_benchmark PRIVATE physics)

option(BUILD_SANDBOX_GUI "Build the GLFW/OpenGL/ImGui application" ON)
if(BUILD_SANDBOX_GUI)
    find_package(OpenGL REQUIRED)
    find_package(GLEW REQUIRED)
    find_package(glfw3 3.3 REQUIRED)
    include(FetchContent)
    set(IMGUI_DIR "" CACHE PATH "Optional path to a local Dear ImGui source checkout")
    if(NOT IMGUI_DIR)
        FetchContent_Declare(imgui
            GIT_REPOSITORY https://github.com/ocornut/imgui.git
            GIT_TAG v1.91.9b
            GIT_SHALLOW TRUE)
        FetchContent_MakeAvailable(imgui)
        set(IMGUI_DIR ${imgui_SOURCE_DIR})
    endif()
    add_library(imgui_backend STATIC
        ${IMGUI_DIR}/imgui.cpp
        ${IMGUI_DIR}/imgui_draw.cpp
        ${IMGUI_DIR}/imgui_tables.cpp
        ${IMGUI_DIR}/imgui_widgets.cpp
        ${IMGUI_DIR}/backends/imgui_impl_glfw.cpp
        ${IMGUI_DIR}/backends/imgui_impl_opengl3.cpp)
    target_include_directories(imgui_backend PUBLIC ${IMGUI_DIR})
    target_link_libraries(imgui_backend PUBLIC glfw OpenGL::GL ${CMAKE_DL_LIBS})
    add_executable(PhysicsSandbox main.cpp Renderer.cpp GUIManager.cpp)
    target_link_libraries(PhysicsSandbox PRIVATE physics camera imgui_backend GLEW::GLEW OpenGL::GL glfw)
endif()
