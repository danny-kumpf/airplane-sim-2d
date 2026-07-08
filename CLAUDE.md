# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Running the game

Run from the **repository root** (asset paths like `sprites\thrust_indic.png` are resolved relative to the CWD):

```
python main.py
```

Controls: Left/Right arrows adjust thrust; mouse drags the vertical dial to set elevator (tail) angle; `G` toggles landing gear; scroll wheel zooms. The game ends the moment any part of the plane except the landing gear touches the ground (`y < 0`).

## Environment

- Managed with **uv** (`uv.lock`, `pyproject.toml`). Python is pinned to `==3.9.1`, `numpy==1.20.1`, `pygame==2.0.1` — these are old, deliberately exact pins; don't casually bump them.
- `uv sync` sets up `.venv`. `uv run python main.py` runs the game inside it.
- This is a **non-packaged (virtual) project**: `pyproject.toml` sets `[tool.uv] package = false`, so there is no build backend and nothing gets installed as a wheel — it's an app you run, not a library. The game is the set of flat top-level modules at the repo root, not a package. Don't reintroduce a `[build-system]`, a `src/` layout, or `[project.scripts]` expecting an `airplane_sim_2d` module; the flat modules import each other by bare name (`import Airplane`) and would break inside a package.
- There are **no tests and no configured linter**. Several modules have an `if __name__ == "__main__"` block used for ad-hoc manual checks (e.g. `Airplane.py` prints computed vertices).

## Code layout

The game is five flat modules at the repo root: `main.py`, `Airplane.py`, `Grid.py`, `SpriteClasses.py`, `helpers.py`. They import each other by bare module name, so everything must run with the repo root as the working directory (which is also why the `sprites\...` asset paths resolve).

## Architecture

The main loop in `main.py` is a fixed-structure pygame loop: poll events → apply control inputs to the `Airplane` → step physics (`A.recalculate_state(elapsed)`) → update world objects → draw the main screen and a fixed-zoom inset (`zoom_screen`) → `pygame.display.update()`. `elapsed` is derived from measured FPS, so **physics is coupled to frame rate** (not a fixed timestep).

### Coordinate system

Two frames, bridged by one function:

- **Real/world coords** (meters): origin at screen center, +x right, **+y up**. All physics and geometry live here.
- **Display coords** (pixels): origin top-left, +x right, **+y down** — pygame's convention.

`helpers.real_coords_to_disp_coords(coords, camera_pos, screen_size_m, ppm)` is the single conversion point (handles the y-flip and camera/zoom). It expects points as a **2×N array** (row 0 = x, row 1 = y), not N×2. `ppm` = pixels-per-meter and is the zoom level; the camera follows the plane's center of mass (`cam_pos = A.x_cm`).

### Physics (`Airplane.py`)

`Airplane` is a rigid body with state `x_cm`, `v_cm`, `theta` (heading), `omega` (angular velocity). Each `recalculate_state(dt)` step sums forces/torques and does explicit Euler integration:

- **Wing and tail** aerodynamic lift/drag via the shared `_lift_drag` static method, using angle-of-attack from the velocity vector. The tail angle is the elevator control; `_dW`/`_dT` are moment arms from the CM used to turn forces into torques (`helpers.cross_2d`).
- **Thrust** acts along the plane's orientation; gravity is constant.
- **Landing gear** — two `LandingGear` spring-damper struts (`k`, `b`) with their own wheel mass and state. Each has its own `update()` called *after* the plane integrates (comment notes this avoids stuttering). Gear ground-contact force is what lets the plane land without crashing.

Crash detection lives in `calculate_vertices()`: it sets `self.is_crashed` when any body vertex has `y < 0`. Landing-gear vertices are excluded, which is why you can touch down on the wheels.

Geometry is defined once in a reference configuration (the `*_coords0` / `_orientation0` arrays) and rotated into place each frame via `helpers.rotmat_2d(theta)`. Vectors are stored as 2×N columns and transposed in and out for the `.dot()` rotations.

### Other modules

- `Grid.py` — draws the world-space reference grid; recomputes visible gridline positions from camera + screen size each frame.
- `SpriteClasses.py` — `ElevatorNeedle` (the draggable HUD dial; its pixel y-position, clamped 285–545, is mapped back into `A.tail_angle` in `main.py`) and `Ground` (grass/dirt polygons drawn only when the ground is on-screen).
- `helpers.py` — `rotmat_2d`, `cross_2d`, `dot_2d`, and the coordinate conversion above.
