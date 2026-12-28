"""Opt-in DT evidence index. Never transfers local files or mutates a repository."""
from datetime import timedelta, timezone
import hashlib
import json
from pathlib import Path
import re
import subprocess

import drive
import registry

REPO = "https://github.com/KamikenSamba/carla-research-projects"
SHA = re.compile("[0-9a-f]{40}")
BLOCK = re.compile(r"credential|secret|token|password|private.?key|oauth|research_ogm|\.env|\.pem|\.key", re.I)


def relative(name):
    if (not isinstance(name, str) or BLOCK.search(name)
            or not all(registry.ID.fullmatch(part) for part in name.split("/"))):
        raise ValueError("unsafe relative path")
    return name


def pushed(git, commit):
    # No local ref names, hashes or paths are sent to GitHub.
    refs = git("ls-remote", "--heads", REPO + ".git").decode().splitlines()
    for line in refs:
        head = line.split()[0]
        if SHA.fullmatch(head):
            try:
                git("merge-base", "--is-ancestor", commit, head)
                return True
            except subprocess.CalledProcessError:
                continue
    return False


def github(git, ref, digest, size, cache):
    commit, path = ref["commit"], relative(ref["path"])
    if (not SHA.fullmatch(commit) or not path.startswith(("dt_risk_prediction_project/",
            "tools/research_share/", "review_data/")) or Path(path).suffix.lower() not in
            {".py", ".md", ".toml", ".json", ".csv", ".yaml", ".yml"} or size > 1024**2):
        raise ValueError("not a pinned lightweight DT reference")
    if path.lower().endswith((".csv", ".json")) and ref.get("approved_sha256") != digest:
        return None, "未共有・軽量データの承認なし"
    try:
        if commit not in cache:
            cache[commit] = pushed(git, commit)
        if not cache[commit]:
            return None, "未共有・未pushまたは公開履歴未確認"
        obj = f"{commit}:{path}"
        if git("cat-file", "-s", obj).strip() != str(size).encode():
            return None, "未共有・サイズ不一致"
        blob = git("cat-file", "blob", obj)
        if hashlib.sha256(blob).hexdigest() != digest:
            return None, "未共有・SHA-256不一致"
    except (OSError, subprocess.SubprocessError):
        return None, "未共有・参照不能"
    return f"{REPO}/blob/{commit}/{path}", "公開履歴とGit blob照合"


def private_file(config, ref, digest, size):
    folder, file_id = config["folder"], ref["file_id"]
    if not all(re.fullmatch("[A-Za-z0-9_-]{10,160}", key) for key in (folder, file_id)):
        raise ValueError("invalid Drive id")
    if ref.get("approved_sha256") != digest or size > config["max_bytes"]:
        return None, "未共有・承認対象外"
    try:
        with drive.make_session(config["credential_file"]) as session:
            for key in (folder, file_id):
                url = drive.DRIVE + key
                drive.check_permissions(session, config, url)
                meta = drive.request(session, "GET", url, params={
                    "fields": "trashed,mimeType,parents,size,sha256Checksum,driveId"})
                if meta.get("trashed") is not False or meta.get("driveId"):
                    raise RuntimeError()
                if key == folder and meta["mimeType"] != "application/vnd.google-apps.folder":
                    raise RuntimeError()
            if (meta.get("parents") != [folder] or meta.get("sha256Checksum") != digest
                    or meta.get("size") != str(size)):
                raise RuntimeError()
    except (OSError, RuntimeError, ValueError, KeyError):
        return None, "未共有・Drive権限または内容未確認"
    return f"https://drive.google.com/file/d/{file_id}/view", "非公開ACL・親・Drive SHA-256照合"


def build(settings, runs, root, git):
    manifests, cache = {}, {}
    for spec in settings["runs"]:
        key = registry.token(spec["run_id"])
        run = runs[key]
        if (run["run_id"] != key or key in manifests or run["availability"] != "VERIFIED"
                or run["manifest_sha256"] != spec["manifest_sha256"]
                or not registry.HEX.fullmatch(spec["manifest_sha256"])):
            raise ValueError("duplicate or unverified experiment")
        folder = root / run["location"]
        if not folder.resolve(strict=True).is_relative_to(root.resolve()):
            raise ValueError("outside DT data")
        if registry.file_sha(registry.secure_file(folder, registry.RUN_FILE)) != spec["manifest_sha256"]:
            raise ValueError("changed manifest")
        code = run["code"]
        dirty = code.get("dirty", spec.get("dirty"))
        if "dirty" in spec and spec["dirty"] != dirty:
            raise ValueError("contradictory dirty flag")
        if dirty is not None and type(dirty) is not bool:
            raise ValueError("invalid dirty flag")
        if spec["mode"] not in ("OFFLINE", "CARLA") or (run["result"] == "OFFLINE" and spec["mode"] != "OFFLINE"):
            raise ValueError("invalid execution mode")
        seed = spec.get("seed")
        if seed is not None and type(seed) is not int:
            raise ValueError("invalid seed")
        info = dict(schema="dt-review/v1", domain="traffic-digital-twin", run_id=key,
                    occurred_jst=registry.event_time(run["occurred_at"]).astimezone(
                        timezone(timedelta(hours=9))).isoformat(), result=run["result"],
                    mode=spec["mode"], conditions=registry.safe_text(run["conditions"]),
                    seed=seed, map=registry.token(spec.get("map", "UNKNOWN")),
                    version=registry.token(spec.get("version", "UNKNOWN")),
                    manifest_sha256=spec["manifest_sha256"], research_commit=code.get("head"),
                    fingerprint=code.get("fingerprint"), dirty=dirty, files=[])
        claims = dict(run["evidence"])
        for name, sha in code.get("files", {}).items():
            if name in claims and claims[name] != sha:
                raise ValueError("conflicting file")
            claims[name] = sha
        if code.get("files"):
            canonical = json.dumps(code["files"], sort_keys=True, separators=(",", ":")).encode()
            info["source_files_sha256"] = hashlib.sha256(canonical).hexdigest()
        for name, sha in spec.get("large_files", {}).items():
            if name in claims:
                raise ValueError("duplicate file")
            claims[name] = sha
        if not set(spec.get("links", {})) <= claims.keys():
            raise ValueError("unregistered file")
        for name, sha in claims.items():
            path = registry.secure_file(folder, relative(name))
            size = path.stat().st_size
            if not registry.HEX.fullmatch(sha) or registry.file_sha(path) != sha:
                raise ValueError("evidence hash mismatch")
            ref = spec.get("links", {}).get(name, {})
            uri, reason = None, "未共有・ローカルのみ"
            medium = ref.get("medium", "local")
            if medium == "github":
                uri, reason = github(git, ref, sha, size, cache)
            elif medium == "drive":
                uri, reason = private_file(settings["drive"], ref, sha, size)
            elif medium != "local":
                raise ValueError("unknown medium")
            info["files"].append(dict(path=name, sha256=sha, bytes=size, medium=medium,
                                      uri=uri, evidence_commit=ref["commit"] if medium == "github" else None,
                                      access=reason, ChatGPT="UNKNOWN", Muse="UNKNOWN"))
        # Separately pinned public references are not evidence of what was executed.
        for ref in spec.get("references", []):
            name = relative(ref["path"])
            digest, size = ref["sha256"], ref["bytes"]
            if (name in claims or not registry.HEX.fullmatch(digest)
                    or type(size) is not int or size <= 0):
                raise ValueError("invalid reference")
            claims[name] = digest
            uri, reason = github(git, ref, digest, size, cache)
            info["files"].append(dict(path=name, sha256=digest, bytes=size, medium="github",
                                      uri=uri, evidence_commit=ref["commit"], access="参考資料・"+reason,
                                      ChatGPT="UNKNOWN", Muse="UNKNOWN"))
        by_path = {entry["path"]: entry for entry in info["files"]}
        for receipt in spec.get("readbacks", []):
            entry = by_path[receipt["path"]]
            reader = receipt["reader"]
            if (reader not in ("ChatGPT", "Muse") or entry[reader] != "UNKNOWN"
                    or not entry["uri"] or receipt["uri"] != entry["uri"]
                    or receipt["sha256"] != entry["sha256"]
                    or receipt["status"] not in ("MATCH", "DENIED", "MISMATCH")):
                raise ValueError("unverified or duplicate readback record")
            entry[reader] = receipt["status"] + " " + registry.event_time(receipt["at"]).isoformat()
        manifests[key] = info
    return manifests


def report(manifests):
    lines = ["# 交通DT 相互レビュー用証跡", "ChatGPT・Muse各自の取得確認は別途必要。未確認のHEADを実行コードとみなさない。"]
    for item in manifests.values():
        state = {None: "未確認", True: "未コミット差分あり", False: "clean"}[item["dirty"]]
        lines.append(f"## {item['run_id']} / {item['occurred_jst']} / {item['mode']} / {item['result']}")
        lines.append(f"研究コード基点 {item['research_commit'] or 'UNKNOWN'} / {state} / "
                     f"指紋 {item['fingerprint'] or 'UNKNOWN'} / 元台帳 SHA-256 {item['manifest_sha256']}")
        if "source_files_sha256" in item:
            lines.append("隔離ソース集合 SHA-256 " + item["source_files_sha256"])
        lines.append(f"条件 {item['conditions']} / seed {item['seed'] if item['seed'] is not None else 'UNKNOWN'}"
                     f" / map {item['map']} / version {item['version']}")
        for entry in item["files"]:
            if any(entry[k] != "UNKNOWN" for k in ("ChatGPT", "Muse")):
                lines.append(f"取得記録 {entry['path']} ChatGPT {entry['ChatGPT']} / Muse {entry['Muse']}")
            commit = entry["evidence_commit"] or "—"
            lines.append(f"- {entry['path']} / {entry['bytes']} B / SHA-256 {entry['sha256']} / "
                         f"証跡commit {commit} / {entry['access']} {entry['uri'] or ''}".rstrip())
    return "\n".join(lines) + "\n"
