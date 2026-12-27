"""Verify and summarize the saved Phase 5 capture and restoration formats."""

import csv
import hashlib
import json
import re
from pathlib import Path

from legacy_idm import is_link

FRAME_FILE = "capture_once/source/physical_frames.jsonl"
HEX = re.compile(r"[a-f0-9]{64}")


def require(condition, message):
    if not condition:
        raise ValueError(message)


def evidence_path(root, relative):
    require(isinstance(relative, str) and re.fullmatch(r"[a-zA-Z0-9_./-]+", relative),
            "証跡パスの形式が不正")
    path = Path(relative)
    require(not path.is_absolute() and ".." not in path.parts and bool(path.parts),
            "証跡パスの範囲が不正")
    current = root
    for part in path.parts:
        current = current / part
        require(not is_link(current), "リンクされた証跡は対象外")
    return current


def file_hash(path):
    with path.open("rb") as file:
        return hashlib.file_digest(file, "sha256").hexdigest()


def check_hash(path, expected):
    require(isinstance(expected, str) and bool(HEX.fullmatch(expected.lower()))
            and file_hash(path) == expected.lower(), f"{path.name} のSHA-256が一致しません")


def manifest_entries(directory, name):
    path = evidence_path(directory, name)
    require(path.stat().st_size <= 512 * 1024, "証跡一覧が上限を超過")
    with path.open(encoding="utf-8-sig", newline="") as file:
        rows = list(csv.DictReader(file))
    entries = {row["path"]: row for row in rows}
    require(bool(rows) and len(entries) == len(rows), "証跡一覧が空または重複")
    return entries


def manifest_check(directory, manifest, relative):
    path = evidence_path(directory, relative)
    row = manifest[relative]
    require(path.stat().st_size == int(row["bytes"]), f"{path.name} のサイズが一致しません")
    check_hash(path, row["sha256"])
    return path


def check_frames(path, expected_hash, first, last, vehicles):
    digest = hashlib.sha256()
    count, actors = 0, None
    with path.open("rb") as file:
        for line in file:
            digest.update(line)
            record = json.loads(line)
            frame = first + count
            rows = record["rows"]
            current_actors = {row["logical_actor_id"] for row in rows}
            require(frame <= last and record["frame"] == frame and len(rows) == len(current_actors) == vehicles
                    and all(row["carla_frame"] == frame for row in rows)
                    and (actors is None or actors == current_actors), "生ログのフレームと車両の対応が不正")
            actors = current_actors
            count += 1
    require(count == last - first + 1 and digest.hexdigest() == expected_hash.lower(),
            "生ログの行数またはSHA-256が一致しません")


def capture(directory, read_json):
    summary = read_json(evidence_path(directory, "analysis/verification.json"))
    run = read_json(evidence_path(directory, "capture_once/source/run.json"))
    cleanup = read_json(evidence_path(directory, "capture_once/server_cleanup.json"))
    exit_record = read_json(evidence_path(directory, "capture_once/worker_exit.json"))
    identity = read_json(evidence_path(directory, "capture_once/server_identity.json"))
    hashes = summary["source_manifest_sha256"]
    require(summary["run"] == run and summary["server_cleanup"] == cleanup
            and summary["worker_exit"] == exit_record, "収録・終了記録が不一致")
    for name in ("source/run.json", "server_cleanup.json", "worker_exit.json", "server_identity.json"):
        check_hash(evidence_path(directory, f"capture_once/{name}"), hashes[name])
    raw = evidence_path(directory, FRAME_FILE)
    raw_hash = hashes["source/physical_frames.jsonl"]
    manifest = evidence_path(directory, "artifact_manifest.csv")
    if manifest.is_file():
        rows = manifest_entries(directory, "artifact_manifest.csv")
        require(rows[FRAME_FILE]["sha256"].lower() == raw_hash.lower()
                and int(rows[FRAME_FILE]["bytes"]) == raw.stat().st_size, "収録原本の一覧が不一致")

    frames, vehicles, count = summary["frames"], run["spawned_vehicles"], summary["vehicle_rows"]
    first, last = run["first_frame"], run["last_frame"]
    require(all(type(n) is int and n > 0 for n in (frames, vehicles, count, first, last, identity["pid"]))
            and frames == last - first + 1 and count == frames * vehicles
            and summary["physical_settings_actor_count"] == vehicles and summary["frame_errors"] == [],
            "有効な連続収録を確認できません")
    check_frames(raw, raw_hash, first, last, vehicles)
    require(run["source_control"] == "TrafficManager" and run["status"] == "failed"
            and type(exit_record["exit_code"]) is int and exit_record["exit_code"] > 0
            and summary["verified"] is False and run["snapshot_sha256"] is None
            and summary["package_files"]["physical_capture_manifest.json"] is False,
            "未成立F0の収録形式と一致しません")
    rejects = summary["f0_rejections_at_deadline"]
    require(bool(rejects) and all(type(n) is int and n > 0 for n in rejects.values()), "F0拒否記録なし")
    version, map_name, seed = run["carla_version"], run["map"].split("/")[-1], run["seed"]
    require(bool(re.fullmatch(r"\d+\.\d+\.\d+", version)) and bool(re.fullmatch(r"Town\d{2}(?:HD)?(?:_Opt)?", map_name))
            and type(seed) is int, "実行条件が不正")
    complete = (cleanup.get("complete") is True and cleanup.get("remaining_processes") == []
                and run.get("cleanup_complete") is True and run.get("remaining_owned") == []
                and run.get("settings_restored") is True)
    description = (
        f"CARLA {version} / {map_name} / seed {seed}。{vehicles}台、{frames:,}連続フレーム"
        f"（{first}～{last}）、{count:,}行の観測を保存。定義済みF0成立 0/{sum(rejects.values()):,}。"
        f"ワーカー終了コード {exit_record['exit_code']}。物理予測は未実施。"
        f"後処理・WorldSettings復元は記録上{'確認済み' if complete else '未確認'}。"
    )
    return {"description": description, "raw_hash": raw_hash.lower(), "frames": frames,
            "count": count, "manifest": file_hash(manifest) if manifest.is_file() else None}


def restoration(directory, kind, related, read_json):
    diagnostic = kind == "diagnostic"
    manifest_name = "artifact_manifest.csv" if diagnostic else "review_manifest.csv"
    results = manifest_entries(directory, manifest_name)
    package = "diagnostic_restore_package" if diagnostic else "restore_package"
    preflight_dir = "diagnostic_preflight" if diagnostic else "offline_preflight_verified"
    preflight = read_json(manifest_check(directory, results, f"{preflight_dir}/restore_five_preflight.json"))
    package_manifest = read_json(manifest_check(directory, results, f"{package}/physical_capture_manifest.json"))
    hashes = package_manifest["sha256"]
    for name in ("replay_prefix.json", "f0_snapshot.json", "vehicle_parameters.json", "restoration_input.json"):
        check_hash(manifest_check(directory, results, f"{package}/{name}"), hashes[name])
    frame = preflight["frame_f0"]
    require(type(frame) is int and frame > 0 and package_manifest["mode"] == preflight["mode"] == "restore_five"
            and package_manifest["f0"] == frame and preflight["prefix_sha256"] == hashes["replay_prefix.json"]
            and preflight["restoration_input"] == "PASS" and preflight["actual_carla_restoration"] == "NOT_RUN"
            and preflight["physical_prediction"] == "BLOCKED", "オフライン復元の検証記録が不一致")
    if diagnostic:
        scan = read_json(manifest_check(directory, results, "scan_summary.json"))
        require(related.get("official_manifest") and scan["official_manifest_sha256"] == related["official_manifest"]
                and scan["source_manifest_sha256"] == related["manifest"]
                and scan["official"]["frame"] == related["official_f0"]
                and scan["selected"]["frame_f0"] == frame
                and scan["selected"]["purpose"] == "DIAGNOSTIC_RESTORE_ONLY"
                and preflight["source_initialization_guard"] == "NO_SOURCE_BLOCKER"
                and "heldout_future.json" not in hashes, "診断用復元と正式証跡の対応が不明")
        return f"診断用F0 {frame}。保存データによる初期化ガード照合は通過。実CARLA復元は未実施、物理IDMはBLOCKED。"

    verification = read_json(manifest_check(directory, results, "saved_data_verification.json"))
    require(verification["prior_source_hashes_preserved"]["physical_frames.jsonl"] == related["raw_hash"]
            and verification["observation_frames"] == related["frames"]
            and verification["observation_vehicle_rows"] == related["count"]
            and verification["official_f0"] == frame
            and preflight["source_initialization_guard"] == "BLOCKED", "元収録と正式復元の対応が不明")
    check_hash(manifest_check(directory, results, f"{package}/heldout_future.json"), hashes["heldout_future.json"])
    related.update(official_manifest=file_hash(evidence_path(directory, manifest_name)), official_f0=frame)
    return f"正式F0 {frame}。保存済み観測からの復元入力はPASS、初期化ガードはBLOCKED。実CARLA復元は未実施、物理IDMはBLOCKED。"


def report(config, read_json):
    if config is None:
        return "", []
    root = Path(config["root"])
    require(root.is_absolute() and root.is_dir() and not is_link(root), "Phase 5証跡の保存先を利用できません")
    lines = ["## Phase 5 交通観測・復元検証"]
    issues, captures = [], {}
    for relative in config["captures"]:
        try:
            result = capture(evidence_path(root, relative), read_json)
            captures[relative] = result
            lines += [f"- Phase 5-1 実CARLA観測　{result['description']}", f"  - 証跡 `{relative}`"]
        except (OSError, ValueError, TypeError, KeyError, AttributeError) as error:
            issues.append(f"Phase 5-1 証跡を照合できません（{type(error).__name__}）")
    for item in config["restorations"]:
        try:
            relative, kind = item["path"], item["kind"]
            require(kind in ("official", "diagnostic"), "未対応の復元種別")
            summary = restoration(evidence_path(root, relative), kind, captures[item["capture"]], read_json)
            lines += [f"- Phase 5-2 オフライン復元検証　{summary}", f"  - 証跡 `{relative}`"]
        except (OSError, ValueError, TypeError, KeyError, AttributeError) as error:
            issues.append(f"Phase 5-2 証跡を照合できません（{type(error).__name__}）")
    if len(lines) == 1:
        lines.append("照合できた証跡はありません。")
    return "\n".join(lines) + "\n", issues
