# Contributing

Thanks for considering contributing!

## Development setup

1. Create and activate a virtual environment.
2. Install the package in editable mode with test extras.
3. Run the test suite.

```bash
python3 -m venv .venv
source .venv/bin/activate
python3 -m pip install -U pip
python3 -m pip install -e .[test]
PYTHONPATH=src python3 -m pytest
```

## Code style

- Keep changes focused and minimal.
- Add or update tests when changing behavior.
- Prefer clear, explicit variable names.

## Pull requests

- Describe the problem and the solution.
- Include test results.
- Link to any relevant issues.
