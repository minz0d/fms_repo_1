# Repository checks

Run from the repository root on Python 3.12 with uv. The tree check reads the Git index, so stage only the paths under review before running it. The history check uses two existing commit references. In a shallow clone, fetch the full range first.

```sh
uv sync --locked
uv run --locked ruff format --check .
uv run --locked ruff check .
uv run --locked python -m unittest discover -s tests/repository
uv run --locked python -m unittest discover -s maps/tests -t maps
uv run --locked python -m unittest discover -s Equipment/AMOVehicle/AmoControlBoard/DrivingController/basic_drive/tests -t Equipment/AMOVehicle/AmoControlBoard/DrivingController/basic_drive
uv run --locked python tests/repository/check_tree.py
uv run --locked python tests/repository/check_commits.py origin/dev HEAD
```

For a release use the current remote main commit as the base. The 50 MiB per-blob limit and credential checks cover incoming commits even when a later commit deletes a file. The scanner detects known token formats, private keys and sensitive filenames. Review the staged diff manually for other secrets. Keep output and raw evidence outside the repository.

The checks validate directory guides, selected legacy paths, local Markdown links, source length, Python formatting and lint, and the checks themselves. Add application builds and tests alongside each verified import. There are no application runtimes in the reconstruction commit.
