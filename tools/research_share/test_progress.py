from __future__ import annotations

import tempfile
import unittest
from datetime import timedelta
from pathlib import Path
from unittest.mock import MagicMock, patch

import drive
import progress


class ReportsTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        private = patch.object(progress, "PRIVATE", self.root / "private")
        private.start()
        self.addCleanup(private.stop)
        self.checkout = {"dirty": False, "tree": "b" * 40}
        self.config = {"runs_root": str(self.root / "runs"), "stale_minutes": 60}
        self.run = self.root / "runs" / "20261129_120000"
        self.run.mkdir(parents=True)

    def fixture(self, **summary):
        progress.write_json(self.run / "config_used.json", {
            "mode": "predict", "map": "Town10HD_Opt", "fixed_delta_seconds": 0.05,
            "host": "private-host", "tm_seed": 42,
        })
        progress.write_json(self.run / "summary.json", {
            "run_dir": "C:\\private\\SECRET", "errors_or_warnings": ["SECRET"],
            "completed": True, "reconstructed_actor_count": 2, "collision_count": 0,
            "near_miss_count": 1, **summary,
        })

    def test_legacy_summary_retains_zero_and_does_not_invent_commit(self):
        self.fixture()
        report, ready, issues = progress.experiment_reports(self.config, self.checkout, progress.now())
        self.assertIn("衝突 0", report)
        self.assertIn("コミット `記録なし`", report)
        self.assertNotIn("SECRET", report)
        self.assertNotIn("private-host", report)
        self.assertFalse(ready or issues)

    def test_verified_experiment_must_match_clean_code_and_have_actors(self):
        evidence = {"code_commit": "a" * 40, "code_tree": self.checkout["tree"], "code_dirty": False}
        self.fixture(**evidence)
        _, ready, _ = progress.experiment_reports(self.config, self.checkout, progress.now())
        self.assertEqual(ready, {self.run.name})
        dirty_checkout = self.checkout | {"dirty": True}
        _, ready, _ = progress.experiment_reports(self.config, dirty_checkout, progress.now())
        self.assertEqual(ready, set())
        self.fixture(**evidence, reconstructed_actor_count=0)
        _, ready, _ = progress.experiment_reports(self.config, self.checkout, progress.now())
        self.assertEqual(ready, set())

    def test_old_incomplete_run_and_missing_input_are_detectable(self):
        start = progress.now() + timedelta(hours=2)
        report, ready, issues = progress.experiment_reports(self.config, self.checkout, start)
        self.assertIn(self.run.name, report)
        self.assertEqual(ready, set())
        self.assertTrue(issues)
        _, _, issues = progress.experiment_reports(
            self.config | {"runs_root": str(self.root / "missing")}, self.checkout, start,
        )
        self.assertTrue(issues)

    def test_legacy_idm_is_discovered_in_dt_paths_without_exporting_paths(self):
        target = self.run.parent.parent / "archived" / "private-user-idm-run"
        prediction = {
            "input_kind": "recorded_snapshot", "initial": {"source_run_id": self.run.name},
            "independent_prediction_accuracy": "NOT_EVALUATED", "real_CARLA_trial": "BLOCKED",
            "comparison": [{"T_s": 1.0, "status": "completed", "final_gap_m": 7.25, "minimum_gap_m": 6.8}],
        }
        progress.write_json(target / "prediction_summary.json", prediction)
        unrelated = self.run.parent.parent / "research_ogm_project" / "archived"
        progress.write_json(unrelated / "prediction_summary.json", prediction)
        report, inventory, issues = progress.legacy_idm.reports(
            progress.idm_roots(self.config), progress.small_json, progress.now().timestamp(),
        )
        self.assertIn("最小車間 6.8", report)
        self.assertIn("保存済みSnapshot入力", report)
        self.assertNotIn("private-user", report)
        self.assertEqual(len(inventory["results"]), 1)
        self.assertEqual(inventory["results"][0]["file"], str(target / "prediction_summary.json"))
        self.assertFalse(issues)

    def test_legacy_idm_distinguishes_synthetic_and_sensitivity(self):
        synthetic = self.root / "detail"
        progress.write_json(synthetic / "prediction_summary.json", {
            "input_kind": "synthetic", "initial": {"source_run_id": "scenario"},
            "independent_prediction_accuracy": "NOT_EVALUATED", "real_CARLA_trial": "BLOCKED",
            "comparison": [{"T_s": 2, "status": "contact"}],
        })
        sensitivity = self.root / "sensitivity"
        progress.write_json(sensitivity / "summary.json", {
            "offline_only": True, "risk_accuracy_verified": False,
            "source_code_sha256": {"Analyze_IDM_T.py": "a" * 64}, "historical_actor_states": 600,
            "results": [{"scenario": "saved_low_snapshot", "T_s": 1.5, "status": "completed",
                         "minimum_continuous_gap_m": 12, "minimum_sampled_ttc_s": None}],
        })
        for companion in ("scenario_results.csv", "sensitivity_grid.csv"):
            (sensitivity / companion).write_bytes(b"private raw contents")
        report, inventory, issues = progress.legacy_idm.reports(
            [self.root], progress.small_json, progress.now().timestamp(),
        )
        self.assertIn("合成入力", report)
        self.assertIn("モデル上の接触", report)
        self.assertIn("反実仮想の入力状態 600 件", report)
        self.assertIn("最小サンプルTTC 記録なし", report)
        self.assertNotIn("private raw", report)
        self.assertEqual(len(inventory["results"]), 2)
        self.assertFalse(issues)

    def test_legacy_idm_reports_unreadable_saved_result_and_skips_other_summaries(self):
        (self.run / "prediction_summary.json").write_text("{", encoding="utf-8")
        progress.write_json(self.run / "summary.json", {"unrelated": "CARLA or OGM"})
        report, inventory, issues = progress.legacy_idm.reports(
            [self.root], progress.small_json, (progress.now() + timedelta(minutes=5)).timestamp(),
        )
        self.assertIn("未完了・判読不能・未対応形式　1 件", report)
        self.assertFalse(inventory["results"])
        self.assertEqual(len(issues), 1)

    def test_status_uses_evidence_for_specific_claim(self):
        progress.write_json(progress.PRIVATE / "inputs/status.json", [{
            "title": "機能", "state": "verified", "evidence": {"test": "dt-compile"},
        }])
        self.assertIn("検証中", progress.status_report("head", [], set(), set()))
        self.assertIn("検証済み", progress.status_report("head", [], {"dt-compile"}, set()))

    def test_pass_from_changed_code_is_not_current(self):
        progress.write_json(progress.PRIVATE / "state/tests/dt-compile.json", {
            "stable": True, "exit_code": 0, "fingerprint": "earlier",
            "completed": "2026-11-29T12:00:00+09:00", "commit": "a" * 40,
        })
        lines, passes = progress.test_reports({"fingerprint": "current"})
        self.assertIn("別のコード状態", "\n".join(lines))
        self.assertFalse(passes)

    def test_no_change_keeps_document_bytes_and_mtime(self):
        for name in ("RESEARCH_POLICY.md", "TODO.md"):
            progress.atomic_write(progress.PRIVATE / "inputs" / name, "# Fixture\n")
        progress.write_json(progress.PRIVATE / "inputs/status.json", [])
        start = progress.now()
        docs, _ = progress.render({"stale_minutes": 60}, start)
        paths = {path: path.stat().st_mtime_ns for path in (progress.PRIVATE / "reports").glob("*.md")}
        later, _ = progress.render({"stale_minutes": 60}, start + timedelta(minutes=30))
        self.assertEqual(docs, later)
        self.assertEqual(paths, {path: path.stat().st_mtime_ns for path in paths})

    def test_health_detects_stale_refresh(self):
        progress.write_json(progress.PRIVATE / "state/health.json", {
            "last_refresh": progress.stamp(progress.now() - timedelta(hours=2)),
        })
        with patch("sys.stderr"):
            self.assertEqual(progress.health_check(), 1)

    def test_sync_error_is_persisted_and_check_fails(self):
        config = {"stale_minutes": 30, "drive": DriveTest.config}
        reports = {"EXPERIMENT_RESULTS.md": "検証用の資料\n"}
        with (
            patch.object(progress, "read_inputs", return_value=config),
            patch.object(progress, "render", return_value=(reports, [])),
            patch.object(drive, "sync", side_effect=RuntimeError("Google API が HTTP 403 を返しました")),
            patch("sys.stderr"),
        ):
            self.assertEqual(progress.update(True), 1)
            status = progress.read_json(progress.PRIVATE / "state/health.json")
            self.assertIn("HTTP 403", status["sync_error"])
            self.assertNotEqual(status["report_hash"], status.get("synced_hash"))
            self.assertEqual(progress.health_check(), 1)


class DriveTest(unittest.TestCase):
    config = {
        "document_id": "doc123456789",
        "title": "Fixture",
        "approved_permissions": {"example@example.test": "owner"},
        "credential_file": "/not-used",
    }

    def test_unchanged_skips_credentials_and_network(self):
        content = drive.MARKER + "\n\n同じ本文\n"
        status = {"destination": drive.destination_key(self.config), "synced_hash": drive.hash_text(content)}
        with patch.object(drive, "make_session") as session:
            self.assertFalse(drive.sync(self.config, content, status, MagicMock()))
            session.assert_not_called()

    def test_changed_document_is_guarded_by_revision_and_verified(self):
        content = drive.MARKER + "\n\n日本語と🚗\n"
        initial = (drive.MARKER + "\n", "rev1", "tab1", len(drive.MARKER) + 1)
        verified = (content, "rev2", "tab1", 100)
        status = {}
        with (
            patch.object(drive, "make_session"),
            patch.object(drive, "check_access") as access,
            patch.object(drive, "get_document", side_effect=[initial, verified]),
            patch.object(drive, "request") as request,
        ):
            save = MagicMock()
            self.assertTrue(drive.sync(self.config, content, status, save))
        access.assert_called_once()
        save.assert_called_once()
        update = request.call_args.kwargs["json"]
        self.assertEqual(update["writeControl"], {"requiredRevisionId": "rev1"})
        self.assertEqual(update["requests"][1]["insertText"]["text"], content[:-1])
        self.assertEqual(status["synced_hash"], drive.hash_text(content))

    def test_failed_verification_leaves_attempt_and_can_resolve_without_rewrite(self):
        content = drive.MARKER + "\n\n更新済み\n"
        initial = (drive.MARKER + "\n", "rev1", "tab1", len(drive.MARKER) + 1)
        verified = (content, "rev2", "tab1", 100)
        status = {}
        with (
            patch.object(drive, "make_session"),
            patch.object(drive, "check_access"),
            patch.object(drive, "get_document", side_effect=[initial, TimeoutError, verified]),
            patch.object(drive, "request") as request,
        ):
            with self.assertRaises(TimeoutError):
                drive.sync(self.config, content, status, MagicMock())
            self.assertEqual(status["attempt_hash"], drive.hash_text(content))
            self.assertTrue(drive.sync(self.config, content, status, MagicMock()))
        request.assert_called_once()
        self.assertIsNone(status["attempt_hash"])

    def test_manual_changes_are_never_overwritten(self):
        manual = (drive.MARKER + "\n\n外部編集\n", "rev1", "tab1", 40)
        with (
            patch.object(drive, "make_session"),
            patch.object(drive, "check_access"),
            patch.object(drive, "get_document", return_value=manual),
            patch.object(drive, "request") as request,
        ):
            with self.assertRaisesRegex(RuntimeError, "外部変更"):
                drive.sync(self.config, drive.MARKER + "\n\n新しい本文\n", {}, MagicMock())
        request.assert_not_called()

    def test_first_windows_sync_accepts_only_the_pinned_seed(self):
        seeded = drive.MARKER + "\n\n既存の導入用資料\n"
        content = drive.MARKER + "\n\nWindowsの集計\n"
        config = self.config | {"initial_body_sha256": drive.hash_text(seeded)}
        existing = (seeded, "rev1", "tab1", 80)
        new = (content, "rev2", "tab1", 80)
        with (
            patch.object(drive, "make_session"),
            patch.object(drive, "check_access"),
            patch.object(drive, "get_document", side_effect=[existing, new]),
            patch.object(drive, "request") as request,
        ):
            self.assertTrue(drive.sync(config, content, {}, MagicMock()))
        request.assert_called_once()
        with (
            patch.object(drive, "make_session"),
            patch.object(drive, "check_access"),
            patch.object(drive, "get_document", return_value=existing),
            patch.object(drive, "request") as request,
        ):
            status = {"destination": drive.destination_key(config), "synced_hash": drive.hash_text(content)}
            with self.assertRaisesRegex(RuntimeError, "外部変更"):
                drive.sync(config, content + "change\n", status, MagicMock())
        request.assert_not_called()

    def test_public_link_access_is_rejected(self):
        metadata = {
            "name": "Fixture", "mimeType": "application/vnd.google-apps.document",
            "trashed": False, "capabilities": {"canEdit": True},
        }
        approved = {"type": "user", "role": "owner", "emailAddress": "example@example.test"}
        with patch.object(drive, "request", side_effect=[
            metadata, {"permissions": [approved, {"type": "anyone", "role": "reader"}]},
        ]) as request:
            with self.assertRaisesRegex(RuntimeError, "未承認"):
                drive.check_access(MagicMock(), self.config, "https://example.test/file")
        self.assertEqual(request.call_args.kwargs["params"]["includePermissionsForView"], "published")




class RecoveryTest(unittest.TestCase):
    def test_damaged_checkpoint_requires_approved_destination_and_identical_body(self):
        with tempfile.TemporaryDirectory() as folder:
            state = Path(folder)/"health.json"
            state.write_bytes(bytes(711))
            config = DriveTest.config
            saved = dict(destination=drive.destination_key(config), synced_hash=drive.hash_text("verified"))
            with patch.object(progress, "read_inputs", return_value={"drive": config}), \
                    patch.object(drive, "make_session"), patch.object(drive, "check_access") as access, \
                    patch.object(drive, "get_document") as get:
                with self.assertRaises(ValueError):
                    progress.publication_state(state, True)
                progress.write_json(state.with_name("last-verified.json"), saved)
                get.return_value = ("external edit",)
                with self.assertRaises(RuntimeError):
                    progress.publication_state(state, True)
                self.assertEqual(state.read_bytes(), bytes(711))
                get.return_value = ("verified",)
                self.assertEqual(progress.publication_state(state, True)["synced_hash"], saved["synced_hash"])
                self.assertEqual(access.call_count, 2)


if __name__ == "__main__":
    unittest.main()
