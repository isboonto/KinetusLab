# <img src="docs/img/icon.png" width="44" align="top" alt=""> KinetusLab

**A free Windows app for learning system modelling and control.** Draw a mechanism and its controller as a block
diagram, run it in 3-D with the MuJoCo physics engine, and analyse it.

**[⬇ Download](https://isboonto.github.io/KinetusLab/)** ·
[What is new](https://github.com/isboonto/KinetusLab/releases) ·
[Report a problem](https://github.com/isboonto/KinetusLab/issues) ·
[♥ Sponsor](https://github.com/sponsors/isboonto)

![A gantry crane in KinetusLab: the block diagram on the left, the crane in 3-D on the right](docs/img/main.png)

## What you can do

* **Draw** bodies, joints, motors, electric circuits and controllers (PID, state feedback, MPC), as in Simulink and Simscape.
* **Run** the model and watch it move in 3-D, with every signal in a Scope.
* **Analyse** it: step and frequency response, linear model, poles, free-body diagrams and equations of motion.
* **Program** it in Julia, with the included **Julia Editor** and the
  [KinetusLab.jl](https://github.com/isboonto/KinetusLab.jl) package.
* **Connect** an Arduino board, and read and write its pins while the model runs.

| Analysis | Julia Editor |
|---|---|
| ![The Analysis window with a linear model, its step response and its poles](docs/img/linear.png) | ![Julia Editor with a PID script](docs/img/editor.png) |

## Install

You need Windows 10 or 11 (64-bit). Julia is included, and you need no administrator rights.

1. [Download the setup](https://isboonto.github.io/KinetusLab/) and run it.
2. If Windows warns that the setup is not signed, choose *More info → Run anyway*.
3. Wait while the setup prepares Julia. This takes 15 to 30 minutes, only once.

## First steps

1. Open *File ▸ Examples…* and choose *Gantry crane*.
2. Press **▶ Run** and watch the crane in the 3-D preview.
3. Open **📈 Analyse ▾** and choose *Step response*.

*Help ▸ Teaching guide* explains the rest, with labs for a first course.

## Documentation

| Guide | What is in it |
|---|---|
| [The app](docs/guide/app.md) | Every window, page and block library in detail |
| [Julia](docs/guide/julia.md) | Julia Editor, and driving KinetusLab from Julia |
| [Model files](docs/guide/model-files.md) | The `.kinetus` file format |
| [Setup and updates](docs/guide/installer.md) | How the setup and the updates work |
| [Development](docs/guide/development.md) | Building from the source, code layout and tests |
| [Validation](validation/README.md) | KinetusLab's results compared with MATLAB's |

## Licence

© 2026 Sudchai Boonto. The code is under the [MIT licence](LICENSE); the teaching material is under
[CC BY 4.0](LICENSE-docs.md): share and adapt it, crediting "KinetusLab by Sudchai Boonto". Parts made by others keep
their own licences. KinetusLab is not part of the MuJoCo project; it is powered by the MuJoCo physics engine
(Apache 2.0).
