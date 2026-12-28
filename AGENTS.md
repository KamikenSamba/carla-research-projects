# AGENTS.md

## Repository scope

This repository contains author-maintained CARLA research tools. `research_ogm_project/` covers OGM experiments and `dt_risk_prediction_project/` contains the tracked DT risk-prediction tools. `carla_simulate_project/` is an excluded local reference implementation and must not be added to Git.

This repository is the canonical source for both tracked projects. Create OGM Issues, branches, and Pull Requests here, and keep OGM implementation changes under `research_ogm_project/`.

Use **one Issue = one branch = one Codex task**. Do not commit directly to `main`; use a Pull Request and Squash merge.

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
- Do not perform unrelated refactoring, renaming, dependency upgrades, or bulk formatting.
- Do not add external or senior research code, trained models, CARLA/Unreal files, virtual environments, generated images, videos, point clouds, arrays, logs, archives, or datasets.
- Do not add credentials, tokens, personal information, or machine-specific secrets.
- Keep `carla_simulate_project/` local-only.
- Review `docs/repository_policy.md` before changing tracked scope.
- Before commit, run the relevant checks plus `git diff --check`, `git diff`, and `git status`.

## Branches

Use `feature/`, `fix/`, `refactor/`, `docs/`, `chore/`, or `experiment/` followed by a short kebab-case name.

## 交通デジタルツイン研究の共有

- 終了時に研究用commit・指紋・未コミット状態と実行区分を記録し、run_idごとの証跡索引を確認する。共有先・ファイル・容量・権限・ハッシュを提示して本人承認を受けるまで、研究データをpush・転送しない。GitHubは固定SHA、Driveは承認済み非公開フォルダのみ。参照不能や未共有の理由を残し、ChatGPTとMuseの独立確認は別々に記録する。

- carla-research-projects の交通DT作業では、開始時に安定クローンの docs/dt_risk_prediction/research_share/OPERATION_ja.md を読む。既存の progress.py record で作業Worktreeを登録する。OGM、私的情報、鍵、元ログは対象外。
- 作業終了・中断時に証跡のある試行は record-run で一意の run_id に登録する。未コミットの実装、失敗や未確認事項も含め、record で目的・実施日時（JST）・変更点・条件・結果・次の候補・技術的論点（review）を記録する。実機結果とオフライン検証を区別する。
- 安定クローンの既存5分タスクで同期する。終了時に status で当該記録後の集計・送信または変更なしを確認し、変更時は verify で非公開設定と本文を再取得する。失敗時は入力を保持し原因と未共有範囲を報告する。レビュー用ボードへは投稿しない。追加実験や権限変更は別途承認を得る。
