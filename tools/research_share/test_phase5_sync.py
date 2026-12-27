import hashlib
import json
import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import drive
import phase5_evidence
import progress


class Phase5SyncTest(unittest.TestCase):
    def test_real_capture_requires_nonempty_consistent_frames(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "frames.jsonl"
            empty_hash = hashlib.sha256(b"").hexdigest()
            path.touch()
            with self.assertRaises(ValueError):
                phase5_evidence.check_frames(path, empty_hash, 20, 21, 1)
            records = [
                {"frame": n, "rows": [{"carla_frame": n, "logical_actor_id": "vehicle_1"}]}
                for n in (20, 21)
            ]
            payload = "".join(json.dumps(record) + "\n" for record in records).encode()
            path.write_bytes(payload)
            digest = hashlib.sha256(payload).hexdigest()
            phase5_evidence.check_frames(path, digest, 20, 21, 1)
            with self.assertRaises(ValueError):
                phase5_evidence.check_frames(path, digest, 20, 21, 2)
            with self.assertRaises(ValueError):
                phase5_evidence.check_frames(path, empty_hash, 20, 21, 1)

    def test_missing_phase5_evidence_is_not_promoted_to_results(self):
        with tempfile.TemporaryDirectory() as tmp:
            config = {"root": tmp, "captures": ["missing"], "restorations": []}
            report, issues = phase5_evidence.report(config, progress.small_json)
            self.assertNotIn("実CARLA観測", report)
            self.assertIn("照合できた証跡はありません", report)
            self.assertEqual(len(issues), 1)

    def test_source_state_detects_content_edits_and_retains_unavailable_record(self):
        origin = "https://example.test/project.git"
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            repo = root / "research"
            repo.mkdir()

            def git(*args):
                subprocess.run(["git", *args], cwd=repo, check=True, capture_output=True)

            git("init", "-q")
            git("remote", "add", "origin", origin)
            source = repo / progress.DT
            source.mkdir()
            tracked = source / "tracked.py"
            tracked.write_text("initial = 1\n", encoding="utf-8")
            git("add", "--", progress.DT)
            git("-c", "user.name=Test", "-c", "user.email=test@example.test", "-c", "commit.gpgsign=false", "commit", "-qm", "initial")
            config = {"research_source": {"path": str(repo), "origin": origin}}
            with patch.object(progress, "PRIVATE", root / "private"):
                untracked = source / "untracked.py"
                untracked.write_text("a = 1\n", encoding="utf-8")
                first, issues = progress.active_research(config, progress.now())
                self.assertFalse(issues)
                self.assertEqual(first["changed_count"], 1)
                self.assertIn("untracked.py", first["history"])
                untracked.write_text("a = 2\n", encoding="utf-8")
                second, _ = progress.active_research(config, progress.now())
                self.assertNotEqual(first["fingerprint"], second["fingerprint"])
                self.assertNotIn("a = 2", second["history"])
                with patch.object(progress, "snapshot", side_effect=FileNotFoundError):
                    cached, issues = progress.active_research(config, progress.now())
                self.assertTrue(issues)
                self.assertTrue(cached["cached"])
                self.assertEqual(cached["fingerprint"], second["fingerprint"])

    def test_incomplete_sources_leave_the_remote_document_untouched(self):
        with (
            tempfile.TemporaryDirectory() as tmp,
            patch.object(progress, "PRIVATE", Path(tmp)),
            patch.object(progress, "read_inputs", return_value={"drive": {}}),
            patch.object(progress, "render", return_value=({"report": "preview"}, ["missing evidence"])),
            patch.object(drive, "sync") as sync,
            patch("sys.stderr"),
        ):
            self.assertEqual(progress.update(True), 1)
            sync.assert_not_called()
