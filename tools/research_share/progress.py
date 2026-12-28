"""Generate private traffic digital twin reports from local evidence."""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import sqlite3
import subprocess
import sys
import tempfile
from datetime import datetime, timedelta, timezone
from pathlib import Path

import legacy_idm
import phase5_evidence
import registry

ROOT = Path(__file__).resolve().parents[2]
PRIVATE = ROOT / "docs/dt_risk_prediction/research_share"
DT = "dt_risk_prediction_project"
TOOLS = "tools/research_share"
SCOPES = (DT, TOOLS)
REPORTS = (
    "RESEARCH_POLICY.md", "IMPLEMENTATION_STATUS.md", "EXPERIMENT_RESULTS.md",
    "CHANGELOG.md", "TODO.md",
)
SUITES = {
    "dt-compile": (DT, ("compileall", "-q", DT)),
    "research-share": (TOOLS, ("unittest", "discover", "-s", TOOLS)),
}
JST = timezone(timedelta(hours=9))
RUN_ID = re.compile(r"[0-9]{8}_[0-9]{6}")
SHA = re.compile(r"[0-9a-f]{40,64}")
STATES = {
    "implemented": "実装済み", "verified": "検証済み",
    "verifying": "検証中", "unimplemented": "未実装",
}
IDM_SOURCES = (
    ("d1439cd92b6a07c3f28850a2a6339066379910da", "Predict_DT_IDM.py", "SnapshotからのオフラインIDM予測"),
    ("7fc55c03e57b840603047e5406d5898fc3584fbf", "Analyze_IDM_T.py", "IDM希望車間時間Tのオフライン感度分析"),
)


def now() -> datetime:
    return datetime.now(JST)


def stamp(value: datetime) -> str:
    return value.astimezone(JST).isoformat(timespec="seconds")


def digest(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def read_json(path: Path, default=None):
    try:
        with path.open(encoding="utf-8-sig") as file:
            return json.load(file)
    except FileNotFoundError:
        return default


def atomic_write(path: Path, content: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(
        dir=path.parent, encoding="utf-8", newline="\n", delete=False, mode="w"
    ) as file:
        staging = Path(file.name)
        try:
            file.write(content)
            file.flush()
            os.fsync(file.fileno())
            file.close()
            staging.replace(path)
        finally:
            staging.unlink(missing_ok=True)


def write_json(path: Path, value) -> None:
    atomic_write(path, json.dumps(value, ensure_ascii=False, indent=2) + "\n")


def git(*args: str, repo: Path = ROOT) -> bytes:
    return subprocess.check_output(
        ["git", "--no-optional-locks", *args], cwd=repo, timeout=30, stderr=subprocess.PIPE,
    )


def snapshot(scope: str, repo: Path = ROOT) -> dict:
    head = git("rev-parse", "HEAD", repo=repo).decode().strip()
    tree = git("rev-parse", f"{head}:{scope}", repo=repo).decode().strip() if scope == DT else ""
    options = ("--no-ext-diff", "--no-textconv", "--binary", head, "--", scope)
    diff = git("diff", *options, repo=repo)
    staged = git("diff", "--cached", *options, repo=repo)
    paths = git("ls-files", "--others", "--exclude-standard", "-z", "--", scope, repo=repo).split(b"\0")
    files = {}
    for raw_path in filter(None, paths):
        path = repo / os.fsdecode(raw_path)
        if source_path(os.fsdecode(raw_path)) and not legacy_idm.is_link(path) and path.resolve().is_relative_to(repo):
            with path.open("rb") as source:
                files[raw_path.hex()] = hashlib.file_digest(source, "sha256").hexdigest()
    return {
        "commit": head,
        "fingerprint": digest(git("ls-tree", head, scope, repo=repo) + diff + b"\0" + staged + json.dumps(files).encode()),
        "dirty": bool(diff or staged or files),
        "tree": tree,
    }


def commit_history(head: str, repo: Path = ROOT, scopes: tuple = SCOPES) -> tuple[str, int]:
    lines = [
        "# 変更履歴", "",
        f"- 対象に変更があった最新コミット `{head}`",
        "- 参照元 `git log` / `git diff-tree` / `git status`",
        "",
    ]
    history = git("log", "-12", "--format=%H %cI", head, "--", *scopes, repo=repo).decode()
    for row in history.splitlines():
        commit, date = row.split(" ", 1)
        paths = git(
            "diff-tree", "--root", "-m", "--no-commit-id", "--name-status",
            "--no-renames", "-z", "-r", commit, "--", *scopes, repo=repo,
        ).decode("utf-8", errors="replace").split("\0")
        changes = sorted(set(zip(paths[0::2], paths[1::2])))
        # Only source references are exported. Commit messages and diffs may contain secrets.
        known_paths = [f"`{kind} {path}`" for kind, path in changes if source_path(path)]
        lines.append(
            f"- {stamp(datetime.fromisoformat(date))} `{commit}` "
            f"({len(changes)} 件) " + "、".join(known_paths[:10])
        )
    dirty = git("status", "--porcelain=v1", "--untracked-files=all", "--no-renames", "-z", "--", *scopes, repo=repo)
    changed = [entry.decode("utf-8", errors="replace") for entry in dirty.split(b"\0") if entry]
    references = [f"`{entry}`" for entry in changed if source_path(entry[3:])]
    lines += ["", f"未コミットの対象パス数　{len(changed)}", "、".join(references[:60])]
    return "\n".join(lines) + "\n", len(changed)


def active_research(config: dict, start: datetime) -> tuple[dict | None, list[str]]:
    configured = config.get("research_source")
    if configured is None:
        return None, []
    path = Path(configured["path"])
    cache_path = PRIVATE / "state/research-source.json"
    previous = read_json(cache_path, {})
    try:
        if not path.is_absolute() or not path.is_dir():
            raise ValueError("研究チェックアウトのパスを利用できません")
        repo = path.resolve(strict=True)
        toplevel = Path(os.fsdecode(git("rev-parse", "--show-toplevel", repo=repo).strip())).resolve()
        origin = git("remote", "get-url", "origin", repo=repo).decode().strip()
        if repo != toplevel or origin != configured["origin"]:
            raise ValueError("研究チェックアウトのルートまたはoriginが一致しません")
        current = snapshot(DT, repo)
        latest = git("rev-list", "-1", current["commit"], "--", DT, repo=repo).decode().strip()
        history, count = commit_history(latest, repo, (DT,))
        if current != snapshot(DT, repo):
            raise ValueError("読み取り中に研究チェックアウトが更新されました")
    except (OSError, ValueError, subprocess.SubprocessError) as error:
        cached = previous.get("path") == str(path) and previous.get("origin") == configured["origin"]
        details = str(error) if isinstance(error, ValueError) else type(error).__name__
        return ({**previous, "cached": True} if cached else None), [f"最新研究コードを取得できません（{details}）"]

    result = {**current, "path": str(path), "origin": origin, "latest": latest,
              "history": history, "changed_count": count}
    if result != {key: value for key, value in previous.items() if key != "recorded"}:
        write_json(cache_path, {**result, "recorded": stamp(start)})
    return result, []


def source_path(path: str) -> bool:
    parts = path.lower().split("/")
    if any(part.startswith((".", "credential", "secret", "token")) for part in parts):
        return False
    return bool(re.fullmatch(
        r"(?:dt_risk_prediction_project|tools/research_share)/[a-zA-Z0-9_/.-]+\.(?:py|md|ps1|json)",
        path,
    ))


def record_test(name: str) -> int:
    scope, command = SUITES[name]
    before = snapshot(scope)
    started = stamp(now())
    log_path = PRIVATE / "state/tests" / f"{name}.log"
    result = subprocess.run(
        [sys.executable, "-m", *command], cwd=ROOT,
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, check=False,
    )
    atomic_write(log_path, result.stdout.decode("utf-8", errors="replace"))
    after = snapshot(scope)
    write_json(log_path.with_suffix(".json"), {
        "started": started, "completed": stamp(now()), "commit": before["commit"],
        "fingerprint": before["fingerprint"], "exit_code": result.returncode,
        "dirty": before["dirty"],
        "stable": before["fingerprint"] == after["fingerprint"],
    })
    if result.stdout:
        sys.stdout.buffer.write(result.stdout)
    return result.returncode


def test_reports(checkout: dict) -> tuple[list[str], set[str]]:
    lines = ["", "## 同期専用クローンのオフライン検証", ""]
    current_passes = set()
    for name, (scope, _) in SUITES.items():
        source = f"state/tests/{name}.json"
        record = read_json(PRIVATE / source)
        if record is None:
            lines.append(f"- {name}　記録なし")
            continue
        current = checkout if scope == DT else snapshot(scope)
        matches = record["stable"] and record["fingerprint"] == current["fingerprint"]
        outcome = "成功" if record["exit_code"] == 0 else "失敗"
        applicability = "現在の対象コード" if matches else "別のコード状態"
        worktree = "＋作業ツリーの変更" if record.get("dirty") else ""
        lines.append(
            f"- {name}　{outcome}（{applicability}）　{record['completed']}　"
            f"コミット `{record['commit']}`{worktree}　参照元 `{source}`"
        )
        if matches and record["exit_code"] == 0:
            current_passes.add(name)
    return lines, current_passes


def small_json(path: Path, max_bytes: int = 65_536) -> dict:
    if legacy_idm.is_link(path):
        raise ValueError("実験ログがシンボリックリンクです")
    with path.open("rb") as file:
        data = file.read(max_bytes + 1)
    if len(data) > max_bytes:
        raise ValueError("実験ログが上限を超えています")
    value = json.loads(data.decode("utf-8-sig"))
    if not isinstance(value, dict):
        raise ValueError("実験ログはJSONオブジェクトである必要があります")
    return value


def recorded_time(value, fallback: float) -> str:
    try:
        parsed = datetime.fromisoformat(value)
        if parsed.tzinfo is not None:
            return stamp(parsed)
    except (TypeError, ValueError):
        pass
    return stamp(datetime.fromtimestamp(fallback, JST)) + "（ファイル更新時刻）"


def safe_id(value, pattern: str) -> str:
    if isinstance(value, str) and re.fullmatch(pattern, value):
        return value
    return "記録なし"


def experiment_reports(config: dict, checkout: dict, start: datetime) -> tuple[str, set[str], list[str]]:
    lines = ["# CARLA 実験結果", "", "対象　交通デジタルツインの実行要約", ""]
    ready = set()
    issues = []
    if config.get("runs_root") is None:
        return "\n".join(lines + ["実験の入力先は未設定。確認済みの結果は掲載していない。", ""]), ready, issues
    runs_root = Path(config["runs_root"])
    if not runs_root.is_absolute() or not runs_root.is_dir():
        return "\n".join(lines + ["設定したDT実験の入力先を取得できなかった。", ""]), ready, ["DT実験の入力先に接続できません"]
    runs = sorted(
        (path for path in runs_root.iterdir()
         if RUN_ID.fullmatch(path.name) and path.is_dir() and not path.is_symlink()),
        reverse=True,
    )
    pending = []
    completed_rows = []
    for run in runs:
        summary_file = run / "summary.json"
        config_file = run / "config_used.json"
        try:
            summary = small_json(summary_file)
            settings = small_json(config_file)
            mode = settings.get("mode")
            completed = summary.get("completed")
            if (mode not in ("capture", "predict", "all") or type(completed) is not bool
                    or not isinstance(summary.get("errors_or_warnings"), list)
                    or not isinstance(settings.get("fixed_delta_seconds"), (float, int))
                    or summary.get("run_id", run.name) != run.name):
                raise ValueError("DT V1の形式と一致しません")
        except (OSError, ValueError):
            pending.append(run.name)
            latest_write = datetime.fromtimestamp(run.stat().st_mtime, JST)
            if start - latest_write > timedelta(minutes=config["stale_minutes"]):
                issues.append(f"実験 {run.name} の要約が未完了または判読不能です")
            continue
        details = []
        for key, label in (
            ("reconstructed_actor_count", "再構成車両"), ("collision_count", "衝突"),
            ("near_miss_count", "危険接近"),
        ):
            count = summary.get(key)
            if type(count) is int and count >= 0:
                details.append(f"{label} {count}")
        commit = safe_id(summary.get("code_commit"), SHA.pattern)
        clean = summary.get("code_dirty") is False
        if (completed and mode in ("all", "predict") and len(details) == 3
                and summary["reconstructed_actor_count"] > 0
                and clean and not checkout["dirty"] and commit != "記録なし"):
            if summary.get("code_tree") == checkout["tree"]:
                ready.add(run.name)
        if len(completed_rows) // 4 >= 20:
            continue
        date = recorded_time(summary.get("completed_at"), summary_file.stat().st_mtime)
        seed = settings.get("tm_seed")
        seed_label = str(seed) if type(seed) is int and mode != "capture" else "記録なし"
        map_pattern = r"Town[0-9]{2}(?:HD)?(?:_Opt)?"
        map_name = safe_id(summary.get("loaded_map_name"), map_pattern)
        requested_map = safe_id(summary.get("map_name"), map_pattern)
        version = safe_id(summary.get("carla_server_version"), r"[0-9]+\.[0-9]+\.[0-9]+")
        execution = "コード変更あり" if summary.get("code_dirty") is True else (
            "記録上のコード変更なし" if clean else "コード変更の記録なし"
        )
        controller = summary.get("prediction_controller")
        controller_label = f"　予測制御 {controller.upper()}" if controller in ("idm", "tm") else ""
        completed_rows += [
            f"- **{run.name}**　{'正常終了' if completed else '異常終了'}　{mode}{controller_label}　{date}",
            f"  - コミット `{commit}`（{execution}）　CARLA {version}　"
            f"ロード済みマップ {map_name}　要求マップ {requested_map}　要求TM seed {seed_label}",
            "  - 集計　" + ("、".join(details) if details else "記録なし"),
            f"  - 参照元 `runs/{run.name}/summary.json`、`runs/{run.name}/config_used.json`",
        ]
    lines += completed_rows or ["読み取れた実験要約はない。"]
    if pending:
        lines += ["", "要約未完了・判読不能の実験ID　" + "、".join(pending[:20])]
    lines += ["", "終了状態とイベント件数は、予測精度やリアルタイム性の評価結果とは区別する。", ""]
    return "\n".join(lines), ready, issues


def status_report(scope_commit: str, tests: list[str], passes: set[str], ready: set[str]) -> str:
    lines = [
        "# 実装・検証状況", "",
        f"- 対象に変更があった最新コミット `{scope_commit}`",
        "- 対象　交通デジタルツインの追跡コードと設定済みの検証記録",
        "- 参照元 `inputs/status.json`",
        "",
        "実装済み＝コードあり。検証済み＝項目にひもづく現行コードの証拠あり。"
        "検証中＝確認が未完了。未実装＝対象範囲に実装を確認できていない。",
        "",
    ]
    for item in read_json(PRIVATE / "inputs/status.json"):
        state = item["state"]
        source = item.get("source")
        note = item.get("note", "")
        evidence = item.get("evidence", {})
        suite = evidence.get("test")
        run = evidence.get("run")
        if source and not source_path(source):
            raise ValueError("status.json の参照元は対象プロジェクト内の相対パスにしてください")
        if (suite and suite not in SUITES) or (run and not RUN_ID.fullmatch(run)):
            raise ValueError("status.json の検証証拠が不正です")
        if state == "verified" and (
            not (suite or run) or (suite and suite not in passes) or (run and run not in ready)
        ):
            state = "verifying"
            note += " 現行コードに対応する検証証拠が不足。"
        lines.append(f"- **{STATES[state]}**　{item['title']}")
        if note:
            lines.append(f"  - {note.strip()}")
        if source:
            lines.append(f"  - 参照元 `{source}`")
        if suite or run:
            lines.append(f"  - 検証証拠　{suite or ''} {run or ''}".rstrip())
    return "\n".join(lines + tests) + "\n"


def read_inputs() -> dict:
    config = read_json(PRIVATE / "config.json", {})
    config.setdefault("stale_minutes", 60)
    if type(config["stale_minutes"]) is not int or config["stale_minutes"] < 1:
        raise ValueError("stale_minutes は正の整数にしてください")
    return config


def idm_roots(config: dict) -> list[Path]:
    configured = config.get("idm_roots", [])
    if not isinstance(configured, list) or not all(isinstance(path, str) and path for path in configured):
        raise ValueError("idm_roots は空でないパス文字列の配列にしてください")
    roots = [Path(config["runs_root"]).parent] if config.get("runs_root") else []
    roots.extend(Path(path) for path in configured)
    return list(dict.fromkeys(roots))


def idm_code_evidence() -> list[str]:
    lines = []
    for commit, name, label in IDM_SOURCES:
        source = f"{DT}/{name}"
        try:
            git("cat-file", "-e", f"{commit}:{source}")
        except subprocess.CalledProcessError:
            continue
        lines.append(f"- {label}　参照元 `{source}` @ `{commit}`")
    if not lines:
        return []
    return ["", "## 過去の実装を確認したコミット", "", *lines]


def collect_registry(config, start):
    details = config.get("registry")
    if details is None:
        return None, []
    source = config["research_source"] | {"git_common_dirs":details["git_common_dirs"]}
    state_file = PRIVATE / "state/research-registry.json"
    previous = read_json(state_file, {})
    notes = [small_json(path, 32768) for path in sorted((PRIVATE / "state/task-notes").glob("*.json"))]
    worktrees, warnings = registry.collect_worktrees(source, previous, notes, git, snapshot, DT)
    runs, pending, issues = registry.collect_runs(Path(details["data_root"]), previous, small_json,
                                                  details.get("scan_exclude", []))
    records = dict(worktrees=worktrees, runs=runs, pending=pending, warnings=warnings)
    if previous != records:
        write_json(state_file, records)
    for key, item in worktrees.items():
        if item["availability"] != "ACTIVE":
            continue
        change_id = digest(json.dumps([key,item["branch"],item["path"],item["fingerprint"]]).encode())
        path = PRIVATE / "state/worktree-observations" / (change_id + ".json")
        if not path.exists():
            write_json(path, dict(item, worktree_id=key, first_seen=stamp(start)))
    text = registry.report(worktrees, runs, notes, pending, warnings)
    if "review_index" in details:
        import evidence
        try:
            manifests = evidence.build(details["review_index"], runs, Path(details["data_root"]), git)
            text += "\n" + evidence.report(manifests)
            if not issues:
                write_json(PRIVATE / "state/review-index.json", manifests)
        except (OSError, KeyError, TypeError, ValueError, AttributeError, RuntimeError):
            issues.append("証跡索引を確認できないため共有を保留。前回の索引を保持。")
    return text, issues


def record_research_note(repo, file):
    config = read_inputs()
    if config.get("registry") is None:
        raise ValueError("研究台帳が設定されていません")
    note = registry.record_note(small_json(file,32768),repo.resolve(strict=True),
                                config["research_source"]["origin"],git,snapshot,DT)
    directory = PRIVATE / "state/task-notes"
    identity = digest(json.dumps([note["task_id"],note["note_id"]]).encode())
    destination = directory / (identity + ".json")
    if destination.exists() and read_json(destination) != note:
        raise ValueError("メモIDを再利用できません。別のnote_idを指定してください。")
    if not destination.exists():
        write_json(destination,note)
    print("研究メモ登録 " + note["task_id"] + " / " + note["note_id"] + " / " + note["worktree_id"])
    return 0


def record_run(folder, file):
    config = read_inputs()
    root = Path(config["registry"]["data_root"]).resolve(strict=True)
    folder = folder.resolve(strict=True)
    if not folder.is_dir() or folder==root or not folder.is_relative_to(root):
        raise ValueError("試行の出力先はDTデータルート配下としてください")
    data = small_json(file,32768)
    data["evidence"] = {name:registry.file_sha(registry.secure_file(folder,name))
                        for name in data.pop("evidence_files")}
    if "code_files" in data:
        if "code" in data:
            raise ValueError("実行コードの指定が二重です")
        data["code"] = {"kind":"files","files":{name:registry.file_sha(registry.secure_file(folder,name))
                        for name in data.pop("code_files")}}
    registry.parse_run(data,folder)
    dest = folder / registry.RUN_FILE
    if dest.exists():
        if small_json(dest,32768) != data:
            raise ValueError("既存の試行マニフェストは変更できません")
    else:
        with dest.open("x", encoding="utf8") as stream:
            json.dump(data,stream,ensure_ascii=False,indent=2)
    print("試行を登録 " + data["run_id"])
    return 0


def show_fingerprint(repo):
    config = read_inputs()
    repo = repo.resolve(strict=True)
    _,key = registry.repo_info(git,repo,config["research_source"]["origin"])
    state = snapshot(DT,repo)
    if snapshot(DT,repo) != state:
        raise ValueError("コードの読み取り中にWorktreeが変更されました")
    print(json.dumps(dict(kind="worktree",head=state["commit"],fingerprint=state["fingerprint"],
                          worktree_id=key,dirty=state["dirty"]),ensure_ascii=False))
    return 0


def show_sync_status():
    status = read_json(PRIVATE/"state/health.json", {})
    catalog = read_json(PRIVATE/"state/research-registry.json", {})
    output = {k:status.get(k) for k in ("last_collection_success","last_refresh","last_synced","last_readback","publication",
                                       "last_publication_attempt","refresh_error","sync_error","issues","report_hash")}
    output["worktrees"] = list(catalog.get("worktrees",{}).values())
    output["pending_evidence"] = catalog.get("pending",{})
    output["worktree_warnings"] = catalog.get("warnings",[])
    output["verified_records"] = sum(item["availability"]=="VERIFIED" for item in catalog.get("runs",{}).values())
    print(json.dumps(output,ensure_ascii=False,indent=2))
    return 0


def render(config: dict, start: datetime) -> tuple[dict[str, str], list[str]]:
    checkout = snapshot(DT)
    research, source_issues = active_research(config, start)
    catalog, registry_issues = collect_registry(config,start)
    if catalog is not None and not Path(config["research_source"]["path"]).is_dir():
        # A normal worktree removal preserves the cached display and never selects an unrelated branch.
        source_issues = []
    tests, passes = test_reports(checkout)
    experiments, ready, issues = experiment_reports(config, research or checkout, start)
    phase5_report, phase5_issues = phase5_evidence.report(config.get("phase5"), small_json)
    cutoff = (start - timedelta(minutes=config["stale_minutes"])).timestamp()
    idm_report, inventory, idm_issues = legacy_idm.reports(
        idm_roots(config), lambda path: small_json(path, 512 * 1024), cutoff,
    )
    atomic_write_if_changed(
        PRIVATE / "state/idm-sources.json", json.dumps(inventory, ensure_ascii=False, indent=2) + "\n",
    )
    issues.extend(idm_issues + source_issues + phase5_issues + registry_issues)
    scope_commit = git("rev-list", "-1", checkout["commit"], "--", *SCOPES).decode().strip()
    history = research["history"] if research else commit_history(scope_commit)[0]
    if research:
        source_status = "最後に取得した記録" if research.get("cached") else "研究作業ツリーを現在参照中"
        history = history.replace("# 変更履歴\n\n", f"# 変更履歴\n\n- {source_status}\n"
                                  f"- 作業ツリーのHEAD `{research['commit']}`\n"
                                  f"- 研究コード状態のSHA-256 `{research['fingerprint']}`\n\n", 1)
        if research["dirty"]:
            tests += ["", "同期専用クローンのテストは研究作業ツリーの未コミット実装を検証していません。"]
            passes = set()
        scope_commit = research["latest"]
    elif config.get("research_source"):
        history = "# 変更履歴\n\n研究作業ツリーの記録を取得できません。\n"
        passes = set()
        ready = set()
    drafts = {
        "IMPLEMENTATION_STATUS.md": status_report(scope_commit, tests + idm_code_evidence(), passes, ready),
        "EXPERIMENT_RESULTS.md": "\n\n".join(part.rstrip() for part in (experiments, phase5_report, idm_report) if part) + "\n",
        "CHANGELOG.md": history,
    }
    if catalog is not None:
        drafts["RESEARCH_REGISTRY.md"] = catalog
    for name in ("RESEARCH_POLICY.md", "TODO.md"):
        source = PRIVATE / "inputs" / name
        drafts[name] = source.read_text(encoding="utf-8-sig").rstrip() + f"\n\n参照元 `inputs/{name}`\n"
    reports = {}
    names = REPORTS + (("RESEARCH_REGISTRY.md",) if catalog is not None else ())
    for name in names:
        path = PRIVATE / "reports" / name
        body = drafts[name]
        previous = path.read_text(encoding="utf-8") if path.is_file() else ""
        header, _, old_body = previous.partition("\n\n")
        if old_body == body and header.startswith("最終更新日時　"):
            reports[name] = previous
        else:
            reports[name] = f"最終更新日時　{stamp(start)}\n\n{body}"
            atomic_write(path, reports[name])
    return reports, issues


def publication_state(path, publish):
    """Never trust a missing checkpoint to authorize overwriting a remote document."""
    from drive import DOCS, DRIVE, check_access, destination_key, get_document, hash_text, make_session

    backup = path.with_name("last-verified.json")
    try:
        state = read_json(path)
        if isinstance(state, dict) and state:
            return state
        if not path.exists() and not backup.exists():
            return {}
    except (ValueError, UnicodeError):
        pass
    if not publish:
        raise ValueError("同期状態が破損。run で照合が必要です")
    config = read_inputs()["drive"]
    saved = read_json(backup)
    if not saved or saved.get("destination") != destination_key(config):
        raise ValueError("承認済みの復旧用記録がありません")
    with make_session(config["credential_file"]) as session:
        check_access(session, config, DRIVE + config["document_id"])
        actual = get_document(session, DOCS + config["document_id"])[0]
    if hash_text(actual) != saved["synced_hash"]:
        raise RuntimeError("復旧時に外部変更を検出。共有を保留しました")
    return dict(saved, recovered_at=stamp(now()), last_readback=stamp(now()))


def update(publish: bool) -> int:
    from drive import payload, sync

    start = now()
    status_path = PRIVATE / "state/health.json"
    try:
        health = publication_state(status_path, publish)
    except (ValueError, KeyError, RuntimeError, OSError, TypeError) as error:
        write_json(status_path.with_name("recovery-error.json"),
                   {"at": stamp(start), "result": "BLOCKED", "type": type(error).__name__})
        raise
    status = {**health, "last_started": stamp(start), "refresh_error": "前回の実行は未完了"}
    write_json(status_path, status)
    try:
        config = read_inputs()
        reports, issues = render(config, start)
        content = payload(reports)
        atomic_write_if_changed(PRIVATE / "state/drive-preview.txt", content)
        status.update(
            last_refresh=stamp(now()), refresh_error=None, issues=issues,
            report_hash=digest(content.encode()),
        )
        if not issues:
            status["last_collection_success"] = status["last_refresh"]
        if publish:
            status["last_publication_attempt"] = stamp(start)
            status["publication"] = "BLOCKED" if issues else "UNCONFIGURED"
        if publish and not issues and config.get("drive") is not None:
            try:
                if sync(config["drive"], content, status, lambda: write_json(status_path, status)):
                    status["last_synced"] = stamp(now())
                    status["last_readback"] = status["last_synced"]
                    status["publication"] = "SYNCED"
                    write_json(status_path.with_name("last-verified.json"), status)
                else:
                    status["publication"] = "UNCHANGED"
            except Exception as exc:
                status["publication"] = "ERROR"
                status["sync_error"] = f"{type(exc).__name__}: {exc}"
        write_json(status_path, status)
    except Exception as exc:
        status["refresh_error"] = f"{type(exc).__name__}: {exc}"
        write_json(status_path, status)
        raise
    if issues or (publish and config.get("drive") is not None and status.get("sync_error")):
        print("異常あり。state/health.json を確認してください。", file=sys.stderr)
        return 1
    return 0


def atomic_write_if_changed(path: Path, content: str) -> None:
    if not path.is_file() or path.read_text(encoding="utf-8") != content:
        atomic_write(path, content)


def health_check() -> int:
    from drive import destination_key

    status = read_json(PRIVATE / "state/health.json", {})
    config = read_inputs()
    cutoff = now() - timedelta(minutes=config["stale_minutes"])
    errors = list(status.get("issues", []))
    last = status.get("last_refresh")
    if not last or datetime.fromisoformat(last) < cutoff:
        errors.append("ローカル集計の更新が遅延しています")
    if status.get("refresh_error"):
        errors.append(status["refresh_error"])
    if config.get("drive") is not None:
        if status.get("sync_error"):
            errors.append(status["sync_error"])
        if (
            status.get("report_hash") != status.get("synced_hash")
            or status.get("destination") != destination_key(config["drive"])
        ):
            errors.append("現在の資料が承認済みの同期先で未確認です")
    if errors:
        print("\n".join(errors), file=sys.stderr)
        return 1
    print("正常　最終集計 " + last)
    return 0


def verify_publication() -> int:
    from drive import DOCS, DRIVE, check_access, get_document, hash_text, make_session

    if health_check():
        return 1
    config = read_inputs().get("drive")
    if not config:
        raise ValueError("Google Docsの同期先が未設定です")
    expected = (PRIVATE / "state/drive-preview.txt").read_text(encoding="utf-8")
    status = read_json(PRIVATE / "state/health.json")
    with make_session(config["credential_file"]) as session:
        check_access(session, config, DRIVE + config["document_id"])
        actual = get_document(session, DOCS + config["document_id"])[0]
    if actual != expected or status.get("synced_hash") != hash_text(actual):
        raise RuntimeError("Google Docsの読み戻しとローカルプレビューが一致しません")
    status["last_readback"] = stamp(now())
    write_json(PRIVATE / "state/last-verified.json", status)
    write_json(PRIVATE / "state/health.json",status)
    print("Google Docs read-back SHA-256: " + hash_text(actual))
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=("refresh", "run", "test", "check", "verify", "status", "record", "record-run", "fingerprint"))
    parser.add_argument("--suite", choices=SUITES)
    parser.add_argument("--repo",type=Path)
    parser.add_argument("--file",type=Path)
    parser.add_argument("--folder",type=Path)
    args = parser.parse_args()
    required = {"record":{"repo","file"},"record-run":{"folder","file"},"fingerprint":{"repo"}}
    selected = {k for k in ("repo","file","folder") if getattr(args,k) is not None}
    if selected != required.get(args.command,set()):
        parser.error("コマンドに必要な--repo／--folder／--fileを指定してください")
    if args.command == "fingerprint":
        return show_fingerprint(args.repo)
    if args.command == "status":
        return show_sync_status()
    if (args.command == "test") != (args.suite is not None):
        parser.error("test でのみ --suite を指定してください")
    if args.command == "check":
        return health_check()
    PRIVATE.mkdir(parents=True, exist_ok=True)
    # SQLiteのOSロックを使い、Windows/Linuxで同時実行と強制終了後の再実行に対応する。
    with sqlite3.connect(PRIVATE / "execution.sqlite3", timeout=5) as lock:
        lock.execute("BEGIN EXCLUSIVE")
        if args.command == "record":
            return record_research_note(args.repo,args.file)
        if args.command == "record-run":
            return record_run(args.folder,args.file)
        if args.command == "verify":
            return verify_publication()
        if args.command == "test":
            result = record_test(args.suite)
            refresh_result = update(False)
            return result or refresh_result
        return update(args.command == "run")


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, ValueError, RuntimeError, KeyError, sqlite3.Error, subprocess.SubprocessError) as error:
        sys.exit(str(error))
