from contextlib import redirect_stdout
import io
import json
import hashlib
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import drive
import evidence
import progress
import registry
from test_registry import checkout, dossier


class ReviewTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name).resolve()
        self.git, self.cfg = checkout(self.root / "repo")
        self.folder = self.root / "data/run"
        dossier(self.folder, "run")
        self.runs = registry.collect_runs(self.root / "data", {}, progress.small_json)[0]
        self.run = self.runs["run"]
        self.spec = dict(run_id="run", manifest_sha256=self.run["manifest_sha256"], mode="OFFLINE")
        self.settings = dict(runs=[self.spec])
        self.head = self.git("rev-parse", "HEAD").decode().strip()
        self.path = progress.DT + "/model.py"
        blob = self.git("show", f"{self.head}:{self.path}")
        self.ref = dict(path=self.path, commit=self.head, bytes=len(blob),
                        sha256=hashlib.sha256(blob).hexdigest())

    def remote(self, *args):
        if args[0] == "ls-remote":
            return (self.head + "\trefs/heads/example\n").encode()
        return self.git(*args)

    def build(self):
        return evidence.build(self.settings, self.runs, self.root / "data", self.remote)

    def test_fingerprint_reports_dirty_on_disk(self):
        repo = self.root / "repo"
        with patch.object(progress, "read_inputs", return_value={"research_source": self.cfg}):
            for dirty in (False, True):
                if dirty:
                    (repo / self.path).write_text("local change")
                with redirect_stdout(io.StringIO()) as output:
                    progress.show_fingerprint(repo)
                record = json.loads(output.getvalue())
                self.assertEqual(record["head"], self.head)
                self.assertIs(record["dirty"], dirty)

    def test_pinned_blob_and_distinct_dirty_research_base(self):
        self.run["code"] = dict(kind="worktree", dirty=True, head="b"*40, fingerprint="d"*64)
        self.spec["references"] = [self.ref]
        text = evidence.report(self.build())
        self.assertIn(f"/blob/{self.head}/{self.path}", text)
        self.assertIn("b"*40, text)
        self.assertIn("未コミット", text)
        self.spec["dirty"] = False
        with self.assertRaises(ValueError):
            self.build()

    def test_unpushed_and_wrong_hash_have_no_link(self):
        self.spec["references"] = [self.ref]
        self.ref["sha256"] = "0"*64
        self.assertNotIn("https:", evidence.report(self.build()))
        self.git("-c", "user.name=Fixture", "-c", "user.email=example@example.test",
                 "-c", "commit.gpgsign=false", "commit", "--allow-empty", "-qm", "local")
        self.ref.update(commit=self.git("rev-parse", "HEAD").decode().strip())
        self.assertIn("未push", evidence.report(self.build()))

    def test_no_unapproved_csv_or_unsafe_path(self):
        self.spec["references"] = [self.ref]
        self.ref["path"] = "review_data/sample.csv"
        self.assertIn("承認なし", evidence.report(self.build()))
        for path in ("../escape", "tools/research_share/oauth.json", "research_ogm_project/a.py",
                     "review_data/key.pem", "review_data/x.json:ads", "review_data/.env"):
            self.ref["path"] = path
            with self.assertRaises(ValueError):
                self.build()

    def test_invalid_duplicate_missing(self):
        self.settings["runs"].append(self.spec)
        with self.assertRaises(ValueError):
            self.build()
        self.settings["runs"].pop()
        for digest in (None, "a"*64, "bad"):
            self.run["evidence"]["run_summary.json"] = digest
            with self.assertRaises((TypeError, ValueError)):
                self.build()
        (self.folder / "run_summary.json").unlink()
        with self.assertRaises(OSError):
            self.build()

    def test_drive_read_only_requires_parent_acl_and_sha(self):
        config = dict(folder="folder123456", credential_file="fixture", max_bytes=100,
                      approved_permissions={"fixture@example.test": "owner"})
        file = dict(file_id="sample123456", approved_sha256="a"*64)
        acl = dict(permissions=[dict(type="user", role="owner", emailAddress="fixture@example.test")])
        folder = dict(trashed=False, mimeType="application/vnd.google-apps.folder")
        meta = dict(trashed=False, parents=[config["folder"]], sha256Checksum="a"*64, size="2")
        with patch.object(drive, "make_session"), patch.object(drive, "request") as get:
            for perms, obj, ok in [(acl, meta, True), (acl, dict(meta, parents=[]), False),
                                    (acl, dict(meta, sha256Checksum="b"*64), False),
                                    (dict(permissions=[dict(type="anyone")]), meta, False)]:
                get.side_effect = [acl, folder, perms, obj]
                self.assertEqual(bool(evidence.private_file(config, file, "a"*64, 2)[0]), ok)
            self.assertTrue(all(call.args[1] == "GET" for call in get.call_args_list))

    def test_preview_preserves_last_index_on_failure_and_no_duplicate(self):
        private = self.root / "private"
        cfg = dict(registry=dict(data_root=str(self.root/"data"), review_index=self.settings,
                                 git_common_dirs=self.cfg["git_common_dirs"]), research_source=self.cfg)
        with patch.object(progress, "PRIVATE", private):
            first, issues = progress.collect_registry(cfg, progress.now())
            self.assertFalse(issues)
            self.assertIn("未共有", drive.payload({"index": first}))
            index = private/"state/review-index.json"
            saved = index.read_bytes()
            self.assertEqual(first, progress.collect_registry(cfg, progress.now())[0])
            self.assertEqual(len(progress.read_json(index)), 1)
            (self.folder/"runner.py").write_text("different")
            self.assertTrue(progress.collect_registry(cfg, progress.now())[1])
            self.assertEqual(saved, index.read_bytes())

    def test_reader_receipts_are_specific_to_reader_and_file(self):
        self.spec["references"] = [self.ref]
        row = self.build()["run"]["files"][-1]
        receipt = dict(reader="Muse", path=row["path"], uri=row["uri"], status="DENIED",
                       sha256=row["sha256"], at="2026-01-01T12:00:00+09:00")
        self.spec["readbacks"] = [receipt]
        entry = self.build()["run"]["files"][-1]
        self.assertEqual(entry["ChatGPT"], "UNKNOWN")
        self.assertTrue(entry["Muse"].startswith("DENIED"))
        receipt["sha256"] = "0"*64
        with self.assertRaises(ValueError):
            self.build()
