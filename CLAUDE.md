# Working on cad2yaps

- Each piece of work is a branch that ends in a pull request. Then wait for review.
- Use only cad2ascope's published output (`manifest.json` and the `.glb` files). Never import or copy its code. If something is missing, add it to cad2ascope in a simulator-neutral form.
- Never commit robot exports or models, Onshape URLs, document IDs or API keys. `tests/data` holds only cad2ascope's synthetic `coupled` fixture.
- `mujoco` is pinned to the version YAPS builds against. Change them together.
- Actuators take signal values. `tests/test_convert.py` checks this against its own kinematics, not the converter's.
- Before a pull request: `uv run pytest`, `uv run ruff check .`, `uv run ruff format --check .`
