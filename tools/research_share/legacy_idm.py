"""Read saved offline IDM summaries without importing the research programs."""

from __future__ import annotations

import hashlib
import math
import os
import re
from datetime import datetime, timedelta, timezone
from pathlib import Path

LIMIT = 10_000
MAX_DEPTH = 8
STATUSES = {"completed": "計算完了", "initial_overlap": "初期重なり", "contact": "モデル上の接触"}
SCENARIOS = {
    "saved_low_snapshot": "保存済み低速Snapshot",
    "equal_speed": "合成・同速度",
    "closing": "合成・接近",
    "leader_braking": "合成・先行車減速",
    "contact_stress": "合成・接触条件",
}
EXCLUDED_DIRS = {"research_ogm_project", "carla_simulate_project", "node_modules", "__pycache__", "venv"}


def is_link(path: Path) -> bool:
    return path.is_symlink() or path.is_junction()


def number(value, *, required=False) -> str:
    if type(value) in (int, float) and math.isfinite(value):
        return f"{value:.6g}"
    if required:
        raise ValueError("数値項目が見つかりません")
    return "記録なし"


def snapshot_comparison(data: dict) -> tuple[str, list[str]]:
    input_kind = data.get("input_kind")
    initial, comparison = data.get("initial"), data.get("comparison")
    if (
        input_kind not in ("recorded_snapshot", "synthetic")
        or not isinstance(initial, dict) or not isinstance(initial.get("source_run_id"), str)
        or not isinstance(comparison, list) or not comparison
        or data.get("independent_prediction_accuracy") != "NOT_EVALUATED"
        or data.get("real_CARLA_trial") != "BLOCKED"
    ):
        raise ValueError("Snapshot IDMの保存形式と一致しません")
    kind = "保存済みSnapshot入力" if input_kind == "recorded_snapshot" else "合成入力"
    source_run = initial["source_run_id"]
    source = f"　入力実験ID `{source_run}`" if re.fullmatch(r"[0-9]{8}_[0-9]{6}", source_run) else ""
    rows = [
        f"  - T {number(row.get('T_s'), required=True)} s　{status_label(row)}　"
        f"終端車間 {number(row.get('final_gap_m'))} m　最小車間 {number(row.get('minimum_gap_m'))} m"
        for row in comparison
    ]
    return f"Snapshot IDM（{kind}）　比較 {len(comparison)} 条件{source}", rows[:10]


def status_label(row: dict) -> str:
    state = row.get("status") if isinstance(row, dict) else None
    if state not in STATUSES:
        raise ValueError("オフライン計算の終了状態が不明です")
    return STATUSES[state]


def t_sensitivity(data: dict) -> tuple[str, list[str]]:
    results, sources = data.get("results"), data.get("source_code_sha256")
    if (
        data.get("offline_only") is not True or data.get("risk_accuracy_verified") is not False
        or not isinstance(sources, dict) or "Analyze_IDM_T.py" not in sources
        or not isinstance(results, list) or not results
    ):
        raise ValueError("IDM T感度の保存形式と一致しません")
    rows = [
        f"  - {SCENARIOS[row['scenario']]}　T {number(row.get('T_s'), required=True)} s　{status_label(row)}　"
        f"最小車間 {number(row.get('minimum_continuous_gap_m'))} m　"
        f"最小サンプルTTC {number(row.get('minimum_sampled_ttc_s'))} s"
        for row in results if isinstance(row, dict) and row.get("scenario") in SCENARIOS
    ]
    if len(rows) != len(results):
        raise ValueError("T感度のシナリオを識別できません")
    states = data.get("historical_actor_states")
    count = f"　反実仮想の入力状態 {states} 件" if type(states) is int and states >= 0 else ""
    return f"IDM T感度（理想1D・反実仮想）　比較 {len(results)} 条件{count}", rows[:25]


def reports(roots: list[Path], read_summary, cutoff: float) -> tuple[str, dict, list[str]]:
    lines = ["## 過去のオフラインIDM数値予測", ""]
    inventory = {"roots": [str(root) for root in roots], "results": [], "unreadable": []}
    issues = []
    if not roots:
        return "\n".join(lines + ["探索先は未設定。", ""]), inventory, issues
    candidates = {}
    dir_count = 0
    for root_index, root in enumerate(roots):
        if (not root.is_absolute() or not root.is_dir() or is_link(root)
                or any(part.casefold() in EXCLUDED_DIRS for part in root.parts)):
            issues.append(f"IDM探索先 {root_index + 1} を読み取れません")
            continue
        errors = []
        for folder, children, names in os.walk(root, onerror=errors.append):
            current = Path(folder)
            relative = current.relative_to(root)
            dir_count += 1
            if dir_count > LIMIT:
                issues.append("IDM探索の上限に到達しました。追加探索先を絞ってください")
                break
            allowed = len(relative.parts) < MAX_DEPTH
            children[:] = [
                name for name in sorted(children)
                if allowed and not name.startswith(".") and name.casefold() not in EXCLUDED_DIRS
                and not is_link(current / name)
            ]
            names = set(names)
            types = []
            if "prediction_summary.json" in names:
                types.append(("prediction_summary.json", snapshot_comparison))
            if {"summary.json", "scenario_results.csv", "sensitivity_grid.csv"} <= names:
                types.append(("summary.json", t_sensitivity))
            for name, parser in types:
                file = current / name
                if is_link(file) or file in candidates:
                    continue
                reference = f"{root_index}/{relative.as_posix()}/{name}"
                key = "IDM-" + hashlib.sha256(reference.encode()).hexdigest()[:12]
                candidates[file] = (key, parser)
        if errors:
            issues.append(f"IDM探索先 {root_index + 1} の一部を読み取れません")
        if dir_count > LIMIT:
            break
    rows = []
    for file, (key, parser) in candidates.items():
        modified = None
        try:
            modified = file.stat().st_mtime
            summary = read_summary(file)
            description, metrics = parser(summary)
        except (OSError, ValueError, AttributeError, TypeError, OverflowError):
            inventory["unreadable"].append({"id": key, "file": str(file)})
            if modified is None or modified < cutoff:
                issues.append(f"オフラインIDM {key} の要約を読み取れません")
            continue
        commit = summary.get("code_commit")
        commit = commit if isinstance(commit, str) and re.fullmatch(r"[0-9a-f]{40,64}", commit) else "記録なし"
        inventory["results"].append({"id": key, "file": str(file), "kind": parser.__name__})
        rows.append((modified, key, description, metrics, commit, file.name))
    lines.append("対象　保存済みの数値計算。車両のCARLA実走、独立した危険予測性能の評価は別記録。")
    lines.append("")
    for modified, key, description, metrics, commit, file_name in sorted(rows, reverse=True)[:10]:
        date = datetime.fromtimestamp(modified, timezone(timedelta(hours=9))).isoformat(timespec="seconds")
        lines.extend([f"- **{key}**　{description}　{date}（ファイル更新時刻）",
                      f"  - コミット `{commit}`　参照元 `{key}/{file_name}`", *metrics])
    if rows:
        lines.append(f"\n識別済み {len(rows)} 件（本文は最新10件）。Windows上の原本一覧はローカルに保存。")
    else:
        lines.append("探索範囲内に、読み取れたオフラインIDMの要約はない。")
    if inventory["unreadable"]:
        lines.append(f"未完了・判読不能・未対応形式　{len(inventory['unreadable'])} 件")
    return "\n".join(lines) + "\n", inventory, issues
