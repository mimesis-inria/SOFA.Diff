# SofaDiff

Plugin for differentiable physics in SOFA.

## Installation

Cf installation of SOFA plugins.

### Extensions

The GUI and the Python bindings are separate modules, located in the `extensions` folder:

| Module | CMake option | Default | Requires | Description |
|---|---|---|---|---|
| `SOFA.Diff.imgui` | `PLUGIN_SOFA_DIFF_IMGUI` | `OFF` | SofaImGui | "Loops Controls" window, to interact with the optimizers and the simulation loops |
| `SOFA.Diff.Python3` | `PLUGIN_SOFA_DIFF_PYTHON3` | `ON` if SofaPython3 is found | SofaPython3 | Python module `sofadiff` (`import sofadiff`) |

`SOFA.Diff.imgui` is a SOFA plugin that must be loaded for the window to be available, e.g. `runSofa -l SOFA.Diff.imgui scene.py`.

## Features

Supports:
* Differentiation of static and quasi-static simulations
* Propagation of the gradient back to parameters in the force fields
    * Requires "augmenting" the force field, cf the `ParameterizedSpringForceField` example
    * Or implementation from scratch in Python (cf below)
* Gradient-based optimization of said parameters
* Implementation of components in Python:
    * Optimization algorithm (e.g. gradient descent based on JAX)
    * Parameterized force fields (e.g. force field leveraging JAX autodiff)

Will support:
* Differentiation of dynamic simulations
* Propagation of the gradient back to parameters in projective constraints
* Differentiation through Lagrange constraints & contacts
