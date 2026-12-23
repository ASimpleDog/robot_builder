# AGENTS.md

Instructions for coding agents that work in this repository.

- To change the code or the documentation, read [`docs/en/agents/developing.md`](docs/en/agents/developing.md) first.
- To use the package for a user, read [`docs/en/agents/using.md`](docs/en/agents/using.md).
- Before you finish, run `uv run ruff check`, `uv run ruff format --check` and `uv run pytest`. All three must pass.
- When you change a docstring or a page in `docs/`, also run `uv run python docs/build_docs.py --strict`.
- Write all comments and docstrings in English.
- When you change a page in `docs/en/`, make the same change in `docs/zh/`. Do the same in the other direction.
  Write each language in its own style. Do not translate sentence by sentence.
- The robot file is the source for MuJoCo and for Fusion. Do not put a dimension into only one of the two sides.
- The colours are in `docs/design/tokens.json`, chosen in OKLCH. When you change one, change its copies in
  `src/robot_bones/web/` and `src/robot_bones/shapes.py` too; `tests/test_tokens.py` checks them. The logo files
  are in `docs/design/icons/`.
