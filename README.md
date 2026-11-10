# craziyflie-final-project

Student project repository for Crazyflie drone software.

## Project structure

This repository is intentionally lightweight. Work should be organized by mission:

- `navigation/`
- `simulation/`
- `estimation/`
- `control/`
- `simple_simulation/` (for the simple simulation task)

## Python environment (required)

All contributors should work with a local virtual environment and the shared requirements file.

```bash
python -m venv .venv
source .venv/bin/activate  # Windows: .venv\\Scripts\\activate
pip install -r requirements.txt
```

When new dependencies are needed, add them to `requirements.txt` with explicit versions.

## Team workflow

### 1) Branching and pushing

- Create your own branch for each task.
- Push regularly so work is backed up and visible.
- Keep changes focused and small.

### 2) Commit messages

Use meaningful commit messages that explain intent, e.g.:

- `navigation: add waypoint parser`
- `estimation: fix Kalman update step`
- `simulation: add wind disturbance case`

### 3) Documentation for code and experiments

For every **function, algorithm, simulation, or experiment**, document:

- **Inputs**: type, units, expected ranges/format
- **Outputs**: type, units, meaning
- **Assumptions/constraints**: frame conventions, timing, limits

A short docstring or markdown note next to the code is enough, as long as it is clear.

## Suggested additional norms (for approval)

- Use SI units consistently and document units in code (docstrings/comments near inputs/outputs).
- Angles must be computed in **radians** in the main code; convert to **degrees** only for display/output.
- For rotation representation inside algorithms, use **quaternions** (preferred) or **DCM** (also acceptable).
- Use **Euler angles** only for display/debugging outside the core algorithm logic.
- Add one minimal reproducible example when introducing a new algorithm/simulation.
- Open a pull request early and update it as work progresses.
- Ask for at least one peer review before merging mission-critical changes.
