cmake_minimum_required(VERSION 3.21)
project(swarmnet_gcs VERSION 0.1.0 LANGUAGES CXX)

# SwarmNet Ground Control: a Qt 6 desktop app that controls the SwarmNet backend.
#   sudo apt install qt6-base-dev qt6-base-dev-tools libgl-dev libssl-dev
#   cmake -S gcs -B gcs/build -DCMAKE_BUILD_TYPE=Release && cmake --build gcs/build -j
#   ./gcs/build/swarmnet-gcs

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)

if(MSVC)
    # sources are UTF-8 (symbols in labels); M_PI needs _USE_MATH_DEFINES; keep windows.h's
    # min/max macros away from std::min/std::max
    add_compile_options(/utf-8 /permissive-)
    add_compile_definitions(_USE_MATH_DEFINES NOMINMAX)
    set(GCS_WARNINGS /W3)
else()
    set(GCS_WARNINGS -Wall -Wextra)
endif()

find_package(Qt6 6.2 REQUIRED COMPONENTS Widgets Network Test OpenGL OpenGLWidgets)
find_package(OpenSSL 3 REQUIRED COMPONENTS Crypto)

set(CORE_SOURCES
    src/ApiClient.cpp src/ApiClient.h
    src/Totp.cpp src/Totp.h
    src/UpdateVerifier.cpp src/UpdateVerifier.h
    src/Agent.cpp src/Agent.h
)
add_library(gcs_core STATIC ${CORE_SOURCES})
target_link_libraries(gcs_core PUBLIC Qt6::Core Qt6::Network OpenSSL::Crypto)
target_include_directories(gcs_core PUBLIC src)
set(GCS_VERSION "${PROJECT_VERSION}" CACHE STRING "Version compiled into the app (self-update compares it)")
target_compile_definitions(gcs_core PUBLIC GCS_VERSION="${GCS_VERSION}")
target_compile_options(gcs_core PRIVATE ${GCS_WARNINGS})

add_executable(swarmnet-gcs
    src/main.cpp
    src/MainWindow.cpp src/MainWindow.h
    src/LoginDialog.cpp src/LoginDialog.h
    src/MapView.cpp src/MapView.h
    src/BackendProcess.cpp src/BackendProcess.h
    src/ReleasePanel.cpp src/ReleasePanel.h
    src/CodeEditor.cpp src/CodeEditor.h
    src/SelfUpdatePanel.cpp src/SelfUpdatePanel.h
    src/Paths.cpp src/Paths.h
    src/Theme.cpp src/Theme.h
    src/LiquidGlass.cpp src/LiquidGlass.h
    src/Plate.cpp src/Plate.h
    src/Chrome.cpp src/Chrome.h
    src/WindowFrame.cpp src/WindowFrame.h
    src/Imagery.cpp src/Imagery.h
    src/Py.cpp src/Py.h
    src/Figures.cpp src/Figures.h
    src/Workspace.cpp src/Workspace.h
    src/DesignArea.cpp src/DesignArea.h
    src/Terminal.cpp src/Terminal.h
    src/Viewer3D.cpp src/Viewer3D.h src/FlightPose.h
    src/CadStudio.cpp src/CadStudio.h
    src/FlightBench.cpp src/FlightBench.h
    src/BalanceBench.cpp src/BalanceBench.h
    src/AirfoilBench.cpp src/AirfoilBench.h
    src/ElectronicsBench.cpp src/ElectronicsBench.h
    resources/resources.qrc
)
target_link_libraries(swarmnet-gcs PRIVATE gcs_core Qt6::Widgets Qt6::OpenGL Qt6::OpenGLWidgets)
target_compile_options(swarmnet-gcs PRIVATE ${GCS_WARNINGS})

enable_testing()
add_executable(gcs_tests tests/test_core.cpp)
target_link_libraries(gcs_tests PRIVATE gcs_core Qt6::Gui Qt6::Test)
target_compile_definitions(gcs_tests PRIVATE GCS_FIXTURES="${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures.json")
add_test(NAME gcs_tests COMMAND gcs_tests)

install(TARGETS swarmnet-gcs RUNTIME DESTINATION bin)
