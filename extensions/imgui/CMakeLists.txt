cmake_minimum_required(VERSION 3.12)
project(SOFA.Diff.imgui VERSION 0.1 LANGUAGES CXX)

sofa_find_package(SOFA.Diff REQUIRED)
sofa_find_package(SofaImGui REQUIRED)

set(SOFA_DIFF_IMGUI_SRC_DIR src/sofa/diff/imgui)

set(HEADER_FILES
        ${SOFA_DIFF_IMGUI_SRC_DIR}/config.h.in
        ${SOFA_DIFF_IMGUI_SRC_DIR}/init.h
        ${SOFA_DIFF_IMGUI_SRC_DIR}/LoopsControlsGUI.h
)

set(SOURCE_FILES
        ${SOFA_DIFF_IMGUI_SRC_DIR}/init.cpp
        ${SOFA_DIFF_IMGUI_SRC_DIR}/LoopsControlsGUI.cpp
)

add_library(${PROJECT_NAME} SHARED ${HEADER_FILES} ${SOURCE_FILES})
target_link_libraries(${PROJECT_NAME} PUBLIC SOFA.Diff SofaImGui)

sofa_create_package_with_targets(
        PACKAGE_NAME ${PROJECT_NAME}
        PACKAGE_VERSION ${PROJECT_VERSION}
        TARGETS ${PROJECT_NAME} AUTO_SET_TARGET_PROPERTIES
        INCLUDE_SOURCE_DIR "src"
        INCLUDE_INSTALL_DIR ${PROJECT_NAME}
        RELOCATABLE "plugins"
)
