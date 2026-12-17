# AGENTS.md

## Repository scope

This is the canonical repository for author-maintained CARLA research tools: OGM (`research_ogm_project/`) and DT risk prediction (`dt_risk_prediction_project/`). Keep OGM Issues, branches, and Pull Requests here and its implementation under `research_ogm_project/`.

Use **one Issue = one branch = one Codex task**. Do not commit directly to `main`; use a reviewed Pull Request and Squash merge after CI passes. Follow `docs/WORKFLOW.md`.

## Offline verification

CI intentionally avoids CARLA, GPU, GUI, simulator servers, external reference code, and research datasets. Run:

```powershell
python -m compileall -q research_ogm_project dt_risk_prediction_project
Push-Location research_ogm_project
python -m pytest -q
Get-ChildItem configs -Filter *.json | ForEach-Object {
    Get-Content -Raw -Encoding UTF8 $_.FullName | ConvertFrom-Json | Out-Null
}
Pop-Location
```

For CARLA-dependent changes, record the local CARLA version, map, scenario, seed, configuration, commit hash, output location, and any checks that could not be run. Never make CI depend on private wheels, local absolute paths, or generated data.

## Change rules

- Preserve existing research algorithms, baselines, directory structure, and output formats unless the Issue explicitly changes them.
- Do not perform unrelated refactoring, renaming, dependency upgrades, or bulk formatting. Preserve historical baselines and `legacy/` unless explicitly in scope.
- Do not add external or senior research code, trained models, CARLA/Unreal files, virtual environments, generated images, videos, point clouds, arrays, logs, archives, or datasets.
- Do not add credentials, tokens, personal information, or machine-specific secrets.
- Follow `docs/repository_policy.md`: keep `carla_simulate_project/` and local DT reference materials local-only; stage only intended files explicitly (never `git add .` or `git add -A`).
- Before commit, run the relevant checks plus `git diff --check`, `git diff`, and `git status`. Report actual results and checks not run; never claim unexecuted validation.

## Branches

Use `feature/`, `fix/`, `refactor/`, `docs/`, `chore/`, or `experiment/` followed by a short kebab-case name.
