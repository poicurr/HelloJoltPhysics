cmake_minimum_required(VERSION 3.20 FATAL_ERROR)

project(HelloJolt CXX)

include(FetchContent)

# glad is expected to come from a package manager (e.g. vcpkg).
find_package(glad CONFIG REQUIRED)
find_package(OpenGL REQUIRED)

# -----------------------------------------------------------------------------
# Dependencies: GLFW (FetchContent) + GLAD (find_package)
# -----------------------------------------------------------------------------

# GLFW
set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(GLFW_INSTALL OFF CACHE BOOL "" FORCE)

FetchContent_Declare(
        glfw
        GIT_REPOSITORY "https://github.com/glfw/glfw"
        GIT_TAG "3.4"
)
FetchContent_MakeAvailable(glfw)

# The configurations we support
set(CMAKE_CONFIGURATION_TYPES "Debug;Release;Distribution")

set(DOUBLE_PRECISION OFF)
set(GENERATE_DEBUG_SYMBOLS ON)
set(OVERRIDE_CXX_FLAGS ON)
set(CROSS_PLATFORM_DETERMINISTIC OFF)
set(INTERPROCEDURAL_OPTIMIZATION ON)
set(FLOATING_POINT_EXCEPTIONS_ENABLED OFF)
set(CPP_EXCEPTIONS_ENABLED OFF)
set(CPP_RTTI_ENABLED OFF)
set(OBJECT_LAYER_BITS 16)

set(USE_SSE4_1 ON)
set(USE_SSE4_2 ON)
set(USE_AVX ON)
set(USE_AVX2 ON)
set(USE_AVX512 OFF)
set(USE_LZCNT ON)
set(USE_TZCNT ON)
set(USE_F16C ON)
set(USE_FMADD ON)

# Include Jolt
FetchContent_Declare(
        JoltPhysics
        GIT_REPOSITORY "https://github.com/jrouwe/JoltPhysics"
        GIT_TAG "v5.5.0"
        SOURCE_SUBDIR "Build"
)
FetchContent_MakeAvailable(JoltPhysics)

# Requires C++ 17
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if (MSVC)
        set(CMAKE_VS_PLATFORM_TOOLSET_HOST_ARCHITECTURE "x64")

        if (USE_STATIC_MSVC_RUNTIME_LIBRARY)
                set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
        endif()

        set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} /Zc:__cplusplus /Gm- /MP /nologo /diagnostics:classic /FC /fp:except- /Zc:inline")

        if (ENABLE_ALL_WARNINGS)
                set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} /Wall /WX")
        endif()

        if (GENERATE_DEBUG_SYMBOLS)
                set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} /Zi")
        endif()

        if (NOT CPP_RTTI_ENABLED)
                set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} /GR-")
        else()
                set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} /GR")
        endif()

        if (NOT CPP_EXCEPTIONS_ENABLED)
                string(REPLACE "/EHsc" "" CMAKE_CXX_FLAGS ${CMAKE_CXX_FLAGS})
                set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} /wd4577")
        else()
                set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} /EHsc")
        endif()

        if (OVERRIDE_CXX_FLAGS)
                set(CMAKE_CXX_FLAGS_DEBUG "/GS /Od /Ob0 /RTC1")
                set(CMAKE_CXX_FLAGS_RELEASE "/GS- /Gy /O2 /Oi /Ot")
        endif()

        if ("${CMAKE_CXX_COMPILER_ID}" STREQUAL "MSVC")
                if (CROSS_PLATFORM_DETERMINISTIC)
                        set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} /fp:precise")
                else()
                        set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} /fp:fast")
                endif()
        elseif ("${CMAKE_CXX_COMPILER_ID}" STREQUAL "Clang")
                set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} /showFilenames")
                set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Qunused-arguments")
        endif()
else()
        if (ENABLE_ALL_WARNINGS)
                set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -Werror")
        endif()

        if (GENERATE_DEBUG_SYMBOLS)
                set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -g")
        endif()

        if (NOT CPP_RTTI_ENABLED)
                set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fno-rtti")
        else()
                set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -frtti")
        endif()

        if (NOT CPP_EXCEPTIONS_ENABLED)
                set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fno-exceptions")
        else()
                set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fexceptions")
        endif()

        if ("${CMAKE_CXX_COMPILER_ID}" STREQUAL "GNU")
                set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wno-stringop-overflow -ffp-contract=off")
        else()
                set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -ffp-model=precise")
                if (CMAKE_CXX_COMPILER_VERSION LESS 14 OR CROSS_PLATFORM_DETERMINISTIC)
                        set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -ffp-contract=off")
                endif()
        endif()

        if (OVERRIDE_CXX_FLAGS)
                set(CMAKE_CXX_FLAGS_DEBUG "")
                set(CMAKE_CXX_FLAGS_RELEASE "-O3")
        endif()
        set(CMAKE_CXX_FLAGS_DISTRIBUTION "${CMAKE_CXX_FLAGS_RELEASE}")
endif()

set(CMAKE_EXE_LINKER_FLAGS_DISTRIBUTION "${CMAKE_EXE_LINKER_FLAGS_RELEASE}")

SET_INTERPROCEDURAL_OPTIMIZATION()

# Compile the HelloJolt application
add_executable(HelloJolt src/HelloJolt.cpp)
target_include_directories(HelloJolt PUBLIC ${JoltPhysics_SOURCE_DIR}/..)
target_link_libraries(HelloJolt PRIVATE Jolt glfw glad::glad OpenGL::GL)

if (EMSCRIPTEN)
        target_link_options(HelloJolt PUBLIC -sSTACK_SIZE=1048576 -sINITIAL_MEMORY=134217728)
endif()

set_property(DIRECTORY PROPERTY VS_STARTUP_PROJECT "HelloJolt")
