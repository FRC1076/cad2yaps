# Working on cad2yaps

- Each piece of work is a branch that ends in a pull request. Then wait for review.
- Use only cad2ascope's published output (`manifest.json` and the `.glb` files). Never import or copy its code. The one exception is `web.py`, which runs cad2ascope for the web page, at the tag pinned in `pyproject.toml`. `convert.py` still sees only the folder. If something is missing, add it to cad2ascope in a simulator-neutral form.
- Never commit robot exports or models, Onshape URLs, document IDs or API keys. `tests/data` holds only cad2ascope's synthetic `coupled` fixture and its export zip.
- `mujoco` is pinned to the version YAPS builds against. Change them together, and `MUJOCO` in `scripts/build-web.py` with them.
- `convert.py` must import without `mujoco`, which Pyodide does not have. The web page checks the robot with MuJoCo's web build instead.
- Actuators take signal values. `tests/test_convert.py` checks this against its own kinematics, not the converter's.
- `drive.py` has no window, gamepad or viewer, so tests can drive it. `drive_window.py` (pygame) and `drive_viewer.py` (MuJoCo) are separate processes because macOS gives windows only to a main thread.
- `theme.css`, `mechanisms.js` and `fonts/` come from the pinned cad2ascope when the site is built. Don't add copies to `web/`; what only this page needs goes in `web/style.css`.
- The published page is public. Put nothing in `web/` or the wheel that must stay private.
- Before a pull request: `uv run pytest`, `uv run ruff check .`, `uv run ruff format --check .`
