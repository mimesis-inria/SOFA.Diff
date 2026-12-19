cmake_minimum_required(VERSION 3.12)
project(SOFA.Diff.Python3 VERSION 0.1 LANGUAGES CXX)

sofa_find_package(SOFA.Diff REQUIRED)
if (NOT TARGET SofaPython3::Plugin)
    sofa_find_package(SofaPython3 REQUIRED COMPONENTS Plugin Bindings.Sofa)
endif()

# SP3_add_python_module requires absolute paths for the headers
set(SOFA_DIFF_PYTHON3_SRC_DIR ${CMAKE_CURRENT_SOURCE_DIR}/src/sofa/diff/bindings)

set(HEADER_FILES
        ${SOFA_DIFF_PYTHON3_SRC_DIR}/Binding_GradientBasedOptimizationLoop.h
        ${SOFA_DIFF_PYTHON3_SRC_DIR}/Binding_OptimizationLoop.h
        ${SOFA_DIFF_PYTHON3_SRC_DIR}/Binding_Parameter.h
        ${SOFA_DIFF_PYTHON3_SRC_DIR}/Binding_ParameterizedForceField.h
)

set(SOURCE_FILES
        ${SOFA_DIFF_PYTHON3_SRC_DIR}/Binding_GradientBasedOptimizationLoop.cpp
        ${SOFA_DIFF_PYTHON3_SRC_DIR}/Binding_OptimizationLoop.cpp
        ${SOFA_DIFF_PYTHON3_SRC_DIR}/Binding_Parameter.cpp
        ${SOFA_DIFF_PYTHON3_SRC_DIR}/Binding_ParameterizedForceField.cpp
        ${SOFA_DIFF_PYTHON3_SRC_DIR}/Module_SOFA.Diff.cpp
)

# The Python module is named "sofadiff": it is imported with `import sofadiff`
SP3_add_python_module(
        TARGET       ${PROJECT_NAME}
        PACKAGE      sofadiff
        MODULE       sofadiff
        SOURCES      ${SOURCE_FILES}
        HEADERS      ${HEADER_FILES}
        DEPENDS      SOFA.Diff SofaPython3::Plugin SofaPython3::Bindings.Sofa
)
