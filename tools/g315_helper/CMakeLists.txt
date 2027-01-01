# The WiNRADiO G315 helper process: 32-bit, because WRG315API.DLL is 32-bit and FoxSDR is 64-bit. Built on its own in the Windows
# workflow (cmake -S tools/g315_helper -B build-g315 -A Win32) and staged beside cascade.exe / foxsdr-slint.exe in the installer.
# STANDALONE: it needs only the header source/g315_protocol.hpp and the Windows SDK. The C runtime is static (/MT) so the helper needs
# no 32-bit VC redistributable beside it.
cmake_minimum_required(VERSION 3.20)
if(NOT CMAKE_PROJECT_NAME)
    project(g315_helper CXX)
endif()
if(WIN32)
    add_executable(g315_helper32 "${CMAKE_CURRENT_LIST_DIR}/g315_helper.cpp")
    target_include_directories(g315_helper32 PRIVATE "${CMAKE_CURRENT_LIST_DIR}/../../src")
    target_compile_features(g315_helper32 PRIVATE cxx_std_20)
    target_compile_definitions(g315_helper32 PRIVATE UNICODE _UNICODE)
    if(MSVC)
        target_compile_options(g315_helper32 PRIVATE /W4 /EHsc)
        set_property(TARGET g315_helper32 PROPERTY MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
        target_link_options(g315_helper32 PRIVATE /SUBSYSTEM:WINDOWS /ENTRY:wmainCRTStartup)   # no console window; wmain
    endif()
    set_target_properties(g315_helper32 PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/g315/$<CONFIG>")
    set(CASCADE_G315_HELPER_TARGET g315_helper32 PARENT_SCOPE)
endif()
