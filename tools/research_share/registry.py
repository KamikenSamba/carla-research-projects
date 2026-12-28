"""Inventory DT worktrees and verified research records for the private research report."""
from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess

ID = re.compile(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,119}\Z")
HEX = re.compile(r"[a-f0-9]{64}\Z")
STATES = {"PASS", "PARTIAL", "BLOCKED", "FAIL", "NOT_RUN", "OFFLINE", "IN_PROGRESS", "UNCONFIRMED"}
RUN_FILE = "research-run.json"
EXCLUDED = {".git", ".venv", "__pycache__", ".pytest_cache", "frames", "rgb", "images", "compile_cache"}
UNSAFE = re.compile(r"(?im)-----BEGIN |private_key\s*[:=]|(?:api[_ -]?key|token|password)\s*[:=]\s*\S+")


def token(value):
    if not isinstance(value, str) or not ID.fullmatch(value):
        raise ValueError("invalid research identifier")
    return value


def safe_text(value, limit=600):
    if (not isinstance(value, str) or not value.strip() or len(value) > limit or "\n" in value
            or any(ord(c) < 32 or 0xE000 <= ord(c) <= 0xF8FF for c in value) or UNSAFE.search(value)):
        raise ValueError("invalid report text")
    return value.strip().rstrip("。")


def event_time(value):
    date = datetime.fromisoformat(value)
    if date.utcoffset() is None:
        raise ValueError("record timestamp needs an offset")
    return date


def worktree_slots(git, git_dir):
    raw = git("--git-dir", str(git_dir), "worktree", "list", "--porcelain", "-z", repo=git_dir.parent)
    for record in raw.split(b"\0\0"):
        items = dict(x.split(" ", 1) for x in os.fsdecode(record).split("\0") if " " in x)
        if "worktree" in items and "HEAD" in items:
            yield Path(items["worktree"]), items["HEAD"], items.get("branch", "detached").removeprefix("refs/heads/")


def absolute_git_path(git, repo, arg):
    return Path(os.fsdecode(git("rev-parse", "--path-format=absolute", arg, repo=repo).strip())).resolve()


def repo_info(git, repo, origin):
    if (absolute_git_path(git, repo, "--show-toplevel") != repo
            or git("remote", "get-url", "origin", repo=repo).decode().strip() != origin):
        raise ValueError("repository identity differs")
    common = absolute_git_path(git, repo, "--git-common-dir")
    slot = absolute_git_path(git, repo, "--git-dir")
    return common, hashlib.sha256(os.fsencode(os.path.normcase(str(slot)))).hexdigest()[:16]


def display_path(path):
    if ".codex" in path.parts and path.parent.name not in {"worktrees", ".chatgpt-projects"}:
        if path.parent.parent.name == "worktrees":
            return safe_text(path.parent.name + "/" + path.name, 160)
    return safe_text(path.name, 160)


def collect_worktrees(cfg, previous, notes, git, snapshot, dt):
    origin = cfg["origin"]
    primary = Path(cfg["path"]).resolve()
    stores = {Path(p).resolve() for p in cfg["git_common_dirs"]} | {Path(n["git_common_dir"]) for n in notes}
    old = previous.get("worktrees", {})
    records = {key: dict(item, availability="ARCHIVED") for key, item in old.items()}
    for item in records.values():
        item["tasks"] = []
    seen, warnings = set(), []
    for store in sorted(stores, key=str):
        if not store.is_dir():
            warnings.append("登録済みGitオブジェクトストアが利用不能。既存記録を保持。")
            continue
        try:
            slots = list(worktree_slots(git, store))
        except (OSError, subprocess.SubprocessError):
            warnings.append("Git Worktree一覧を取得できません。既存記録を保持。")
            continue
        for path, head, branch in slots:
            if not path.is_dir():
                continue
            path = path.resolve()
            try:
                common, key = repo_info(git, path, origin)
                if common != store or key in seen:
                    continue
                current = snapshot(dt, path)
                if current["commit"] != head or snapshot(dt, path) != current:
                    raise ValueError("source changed during scan")
                records[key] = dict(current, name=display_path(path), path=str(path), branch=safe_text(branch,180),
                                    primary=path == primary, availability="ACTIVE", tasks=[])
                seen.add(key)
            except (OSError, subprocess.SubprocessError, ValueError):
                warnings.append(f"{display_path(path)} のコード状態は未確認。")
                for key, item in records.items():
                    if item["path"] == str(path):
                        item["availability"] = "UNVERIFIED"
    for item in notes:
        if (key := item["worktree_id"]) in records:
            records[key]["tasks"].append(item["task_id"])
    for item in records.values():
        item["tasks"] = sorted(set(item["tasks"]))
    return records, sorted(set(warnings))


def secure_file(base, relative):
    if not isinstance(relative, str):
        raise ValueError("invalid evidence path")
    leaf = Path(relative)
    if leaf.is_absolute() or leaf.drive or ".." in leaf.parts or not leaf.parts:
        raise ValueError("invalid evidence path")
    if any(p.lower().startswith((".", "credential", "secret", "token")) for p in leaf.parts):
        raise ValueError("private file is not research evidence")
    path = base.joinpath(leaf)
    resolved = path.resolve(strict=True)
    if not resolved.is_file() or not resolved.is_relative_to(base.resolve()) or resolved != path.absolute():
        raise ValueError("evidence must be a regular file inside the result folder")
    return resolved


def file_sha(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def files_verified(directory, claims, maximum=12):
    if not isinstance(claims, dict) or not 1 <= len(claims) <= maximum:
        raise ValueError("unexpected number of evidence files")
    for relative, digest in claims.items():
        if not isinstance(digest, str) or not HEX.fullmatch(digest):
            raise ValueError("missing evidence digest")
        path = secure_file(directory, relative)
        if path.stat().st_size > 64 * 1024**2 or file_sha(path) != digest:
            raise ValueError("evidence exceeds the limit or its digest differs")
    return claims


def parse_run(data, folder):
    if data["schema"] != "dt-research-run/v1" or data["domain"] != "traffic-digital-twin":
        raise ValueError("not a DT run manifest")
    run_id, task_id = token(data["run_id"]), token(data["task_id"])
    result = token(data["result"])
    if result not in STATES:
        raise ValueError("unrecognized result")
    code = data["code"]
    kind = code["kind"]
    if kind == "files":
        code = {"kind":kind, "files":files_verified(folder, code["files"])}
    elif kind == "worktree":
        if not HEX.fullmatch(code["fingerprint"]) or not re.fullmatch(r"[a-f0-9]{40,64}",code["head"]):
            raise ValueError("invalid recorded Worktree code state")
        if "dirty" in code and type(code["dirty"]) is not bool:
            raise ValueError("invalid dirty flag")
        code = {k:code[k] for k in ("kind","head","fingerprint","dirty") if k in code}
    elif kind == "unknown":
        code = {"kind":kind,"reason":safe_text(code["reason"])}
    else:
        raise ValueError("unrecognized code identity")
    claims = files_verified(folder, data["evidence"])
    return dict(run_id=run_id, task_id=task_id, occurred_at=event_time(data["occurred_at"]).isoformat(),
                result=result, code=code, evidence=claims, time_source=safe_text(
                    data.get("timestamp_basis","記録された試行時刻"),160), **{
                    k:safe_text(data[k]) for k in ("title","conditions","finding","verification","next_step")})


def collect_runs(root, previous, read_json, ignored_roots=()):
    old = previous.get("runs", {})
    records = {key: dict(item, availability="UNAVAILABLE") for key, item in old.items()}
    candidates, pending, issues, found, duplicates = {}, {}, [], set(), set()
    root = root.resolve(strict=True)
    ignored = {(root / p).resolve() for p in ignored_roots}
    # Detect explicit manifests throughout the DT data root, including out-of-repository scripts.
    # Report unregistered evidence at dossier granularity to avoid counting each generated log.
    def onerror(_error):
        issues.append("DT証跡フォルダの一部を読み取れません。")
    for directory, dirs, names in os.walk(root, onerror=onerror):
        folder = Path(directory)
        dirs[:] = [d for d in dirs if not d.startswith(".") and d.lower() not in EXCLUDED
                   and not (folder/d).is_symlink() and not os.path.isjunction(folder/d)
                   and folder/d not in ignored]
        rel = folder.relative_to(root)
        if len(rel.parts) >= 2:
            search_root = rel.parts[0]
            if search_root == "04_evidence" and len(rel.parts) == 2:
                if any(n in names for n in ("report_ja.md","artifact_manifest.csv","share_manifest.json","fixed_inputs.json","verification.json")):
                    candidates[rel.as_posix()] = None
            elif search_root == "02_reproduction_runs" and "run_metadata.json" in names:
                candidates[rel.as_posix()] = None
        if RUN_FILE not in names:
            continue
        found.add(rel.as_posix())
        try:
            file = secure_file(folder, RUN_FILE)
            if file.stat().st_size > 32 * 1024:
                raise ValueError("manifest too large")
            before = file_sha(file)
            run = parse_run(read_json(file), folder)
            if before != file_sha(file):
                raise ValueError("manifest changed during validation")
            key = run["run_id"]
            if key in duplicates:
                raise ValueError("run ID reused")
            if key in records and (records[key]["manifest_sha256"] != before or records[key]["location"] != rel.as_posix()):
                if key not in old:
                    pending[records.pop(key)["location"]] = "試行ID重複"
                    duplicates.add(key)
                raise ValueError("run ID reused or stored manifest affected")
            records[key] = dict(run, manifest_sha256=before, location=rel.as_posix(), availability="VERIFIED")
        except (OSError, ValueError, KeyError, TypeError, AttributeError):
            pending[rel.as_posix()] = "マニフェスト要確認"
    for location in candidates.keys()-found:
        if not any(x.startswith(location+"/") for x in found):
            pending[location] = "マニフェスト未登録"
    for item in records.values():
        if item["availability"] != "VERIFIED":
            pending[item["location"]] = "過去の検証記録を保持。原本は現在未確認"
    return records, dict(sorted(pending.items())), sorted(set(issues))


def report(worktrees, runs, notes, pending, warnings):
    active = sum(w["availability"] == "ACTIVE" for w in worktrees.values())
    text = ["# 研究タスクとWorktree", "",
            f"- 発見 {active}件。保存済みの非稼働・未確認 {len(worktrees)-active}件。"
            "研究タスクIDのないWorktreeは未割当。時刻によるブランチ選択は行わない。"]
    for key, item in sorted(worktrees.items(),key=lambda entry:(not entry[1]["primary"],entry[1]["name"],entry[0])):
        # Unassigned clean branches have no recorded task or outstanding DT changes.
        if not (item["primary"] or item["dirty"] or item["tasks"]):
            continue
        tasks = ", ".join(item["tasks"]) or "未割当"
        text.append(f"- {item['name']} / {item['branch']} / {item['availability']}　"
                    f"HEAD {item['commit'][:12]}、コード状態 SHA-256 {item['fingerprint']}、タスク {tasks}。")
    text.extend(f"- {safe_text(warning)}" for warning in warnings[:10])
    text += ["", "# 実装・検証メモと次の作業", ""]
    latest = {}
    for note in sorted(notes,key=lambda n: (event_time(n["occurred_at"]),n["note_id"])):
        latest[(note["task_id"],note["worktree_id"])] = note
    for note in sorted(latest.values(),key=lambda n:event_time(n["occurred_at"]),reverse=True)[:12]:
        verified_refs = [key for key in note.get("run_ids", []) if key in runs
                         and runs[key]["task_id"] == note["task_id"] and runs[key]["availability"]=="VERIFIED"]
        current = worktrees.get(note["worktree_id"],{})
        fingerprint_current = current.get("fingerprint")==note.get("fingerprint")
        result = note["result"] if note["result"]!="PASS" or (verified_refs and fingerprint_current and current.get("availability")=="ACTIVE") else "UNCONFIRMED"
        refs = "。証跡 " + ", ".join(verified_refs) if verified_refs else ""
        text.append(f"- {note['task_id']} / {note['worktree_id']} / HEAD {note['head'][:12]} / {result}"
                    f" / {note['occurred_at']}　{note['feature']}。理由 {note['reason']}"
                    f"。検証 {note['verification']}。次 {note['next_step']}{refs}。")
        if note.get("review"):
            text.append("  - 相互レビュー依頼　" + safe_text(note["review"]))
    text += ["", "# 実験結果のマニフェスト", "",
             f"- 履歴 {len(runs)}件。新形式未登録・要確認 {len(pending)}件。旧形式で掲載済みの項目を含む。ローカル台帳に全履歴を保持。",
             "- VERIFIEDは登録された証跡の整合確認。試行の成否は結果欄を参照。"]
    for item in sorted(runs.values(),key=lambda row:(event_time(row["occurred_at"]), row["run_id"]),reverse=True)[:28]:
        code = item["code"]
        if code["kind"] == "worktree":
            code_text = f"HEAD {code['head'][:12]}、記録されたコード状態 SHA-256 {code['fingerprint']}"
        elif code["kind"] == "files":
            code_text = "照合対象ソース " + "、".join(f"{Path(p).name} SHA-256 {h}" for p,h in code["files"].items())
        else:
            code_text = "コード未確認。"+code["reason"]
        text.append(f"- {item['occurred_at']} / {item['run_id']} / {item['task_id']} / {item['result']} / {item['availability']}"
                    f"　{item['title']}。条件 {item['conditions']}。結果 {item['finding']}。"
                    f"検証 {item['verification']}。次 {item['next_step']}。{code_text}。"
                    f"証跡 {', '.join(Path(p).name for p in item['evidence'])}。時刻根拠 {item['time_source']}。")
    for location, why in list(pending.items())[:12]:
        label = Path(location).name
        label = label if ID.fullmatch(label) else "ID未確認"
        text.append(f"- 未取り込み {label} / {why}。")
    # Keep entire lines when trimming the remote summary. The local catalog keeps every record.
    footer = "- 文書の容量上限により残りはローカル台帳にあります。"
    limit, kept = 64000, []
    for line in text:
        # Suppress cross-project regression counts in legacy DT notes.
        line = re.sub(r"OGM[^。\n、,；;]*", "", line, flags=re.I)
        size = len((line+"\n").encode("utf-8"))
        if size > limit:
            kept.append(footer)
            break
        kept.append(line)
        limit -= size
    return "\n".join(kept)+"\n"


def record_note(data, repo, origin, git, snapshot, dt):
    common, key = repo_info(git, repo, origin)
    if data["schema"]!="dt-research-task/v1" or data["domain"]!="traffic-digital-twin":
        raise ValueError("not a DT task note")
    result = token(data["result"])
    if result not in STATES:
        raise ValueError("unrecognized task result")
    run_ids = data.get("run_ids", [])
    if not isinstance(run_ids, list) or len(run_ids)>8:
        raise ValueError("invalid run references")
    task_id, note_id = token(data["task_id"]), token(data["note_id"])
    state = snapshot(dt,repo)
    if snapshot(dt,repo) != state:
        raise ValueError("worktree changed while recording")
    return dict(task_id=task_id,note_id=note_id,worktree_id=key,git_common_dir=str(common),
                head=state["commit"], fingerprint=state["fingerprint"],
                occurred_at=event_time(data["occurred_at"]).isoformat(), result=result,
                run_ids=[token(k) for k in run_ids],
                **({"review":safe_text(data["review"])} if data.get("review") else {}),
                **{k:safe_text(data[k]) for k in ("feature","reason","verification","next_step")})
