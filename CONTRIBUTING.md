# Contributing to Stoplane

A small reproducer is particularly helpful for unexpected stops. Include the joint order, limits, timestamps, current state, nominal command and expected behavior. Prefer a synthetic URDF and remove private paths and production traces.

## Run the checks

Use a fresh virtual environment at the checkout root with a C++17 compiler and CMake.

```sh
python -m pip install -e ".[test]"
python -m pytest -q
ruff check .
ruff format --check .
cmake -S . -B build/native -DSTOPLANE_TESTS=ON
cmake --build build/native
ctest --test-dir build/native --output-on-failure
```

Reinstall the editable package after changing C++ headers or Python bindings. Keep finite-value checks enabled and avoid fast-math compilation. The native servo test verifies no ordinary C++ heap allocation during repeated ticks. The Python wrapper allocates Python objects.

## Change a controller

For new constraints include a feasible analytical example, an infeasible one and a check of the actual motion after projection. Compare with [the independent oracle](docs/oracle.md) and the [seeded suite](docs/verification.md). Report any change in conservative stops or goal completion.

## Change geometry or the replay

Check the shape coverage for all allowed configurations and state every exclusion. Review the [OpenArm asset sources](docs/openarm.md) and attribution before changing example assets. To refresh the downloadable replay and README animation, install Chromium with Playwright and have ffmpeg on PATH.

```sh
python -m pip install playwright
python -m playwright install chromium
python tools/render_preview.py
```

The renderer also accepts `--chromium` followed by a local executable path. It checks both mesh and capsule views on desktop and mobile layouts.
