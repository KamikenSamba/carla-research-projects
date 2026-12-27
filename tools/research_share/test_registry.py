import hashlib
import json
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

import drive
import progress
import registry

ORIGIN = "https://example.test/dt.git"
STAMP = "2026-12-01T01:00:00+09:00"


def checkout(root):
    root.mkdir()
    def git(*args):
        return subprocess.check_output(["git", *args], cwd=root, stderr=subprocess.PIPE)
    git("init","-q")
    git("remote","add","origin",ORIGIN)
    source=root/progress.DT
    source.mkdir()
    (source/"model.py").write_text("start = 1\n")
    git("add",progress.DT)
    git("-c","user.name=Fixture","-c","user.email=fixture@example.test","-c","commit.gpgsign=false","commit","-qm","baseline")
    common=registry.absolute_git_path(progress.git,root,"--git-common-dir")
    return git, dict(path=str(root),origin=ORIGIN,git_common_dirs=[str(common)])


def note(task="test-task", note_id="test-note"):
    return dict(schema="dt-research-task/v1", domain="traffic-digital-twin", task_id=task,note_id=note_id,
                occurred_at=STAMP, result="IN_PROGRESS",feature="Feature",reason="Why",
                verification="Tests pending",next_step="Run tests")


def dossier(path, run_id):
    path.mkdir(parents=True)
    (path/"run_summary.json").write_text("{}")
    (path/"runner.py").write_text("fixture = True")
    record=dict(schema="dt-research-run/v1",domain="traffic-digital-twin",run_id=run_id,task_id="test-task",
                occurred_at=STAMP, result="BLOCKED", title="Sample", conditions="A",finding="No actors",
                verification="Verified fixture",next_step="Independent review",
                evidence={"run_summary.json":registry.file_sha(path/"run_summary.json")},
                code={"kind":"files","files":{"runner.py":registry.file_sha(path/"runner.py")}})
    (path/registry.RUN_FILE).write_text(json.dumps(record))
    return record


class WorktreeRegistryTests(unittest.TestCase):
    def test_detects_parallel_worktrees_and_preserves_removed_identity(self):
        with tempfile.TemporaryDirectory() as temp:
            root=Path(temp)
            main=(root/"research").resolve()
            git,cfg=checkout(main)
            wt=root/"new-branch"
            git("worktree","add","-qb","experiment/sample",str(wt))
            (wt/progress.DT/"diagnosis.py").write_text("result = 2")
            registration=registry.record_note(note(),wt.resolve(),ORIGIN,progress.git,progress.snapshot,progress.DT)
            items,warnings=registry.collect_worktrees(cfg,{},[registration],progress.git,progress.snapshot,progress.DT)
            self.assertEqual(len(items),2)
            self.assertFalse(warnings)
            self.assertEqual(items[registration["worktree_id"]]["tasks"],["test-task"])
            self.assertEqual(items[registration["worktree_id"]]["branch"],"experiment/sample")
            old=items[registration["worktree_id"]]["fingerprint"]
            (wt/progress.DT/"diagnosis.py").write_text("result = 3")
            new,_=registry.collect_worktrees(cfg,{"worktrees":items},[registration],progress.git,progress.snapshot,progress.DT)
            self.assertNotEqual(old,new[registration["worktree_id"]]["fingerprint"])
            git("worktree","remove","--force",str(wt))
            archive,_=registry.collect_worktrees(cfg,{"worktrees":new},[registration],progress.git,progress.snapshot,progress.DT)
            self.assertEqual(archive[registration["worktree_id"]]["availability"],"ARCHIVED")
            self.assertEqual(archive[registration["worktree_id"]]["fingerprint"],new[registration["worktree_id"]]["fingerprint"])

    def test_registration_adds_independent_store_without_mixing_origin(self):
        with tempfile.TemporaryDirectory() as temp:
            root=Path(temp)
            a=(root/"a").resolve()
            b=(root/"b").resolve()
            _,cfg=checkout(a)
            other,_=checkout(b)
            record=registry.record_note(note(),b,ORIGIN,progress.git,progress.snapshot,progress.DT)
            items,_=registry.collect_worktrees(cfg,{},[record],progress.git,progress.snapshot,progress.DT)
            self.assertEqual(len(items),2)
            other("remote","set-url","origin","https://example.test/other")
            with self.assertRaises(ValueError):
                registry.record_note(note(),b,ORIGIN,progress.git,progress.snapshot,progress.DT)


class EvidenceRegistryTests(unittest.TestCase):
    def test_discovery_pending_and_archived_when_original_has_changed(self):
        with tempfile.TemporaryDirectory() as temp:
            root=Path(temp).resolve()
            new=root/"04_evidence"/"new-run"
            waiting=root/"04_evidence"/"pending"
            waiting.mkdir(parents=True)
            (waiting/"report_ja.md").write_text("No proof")
            old,pending,_=registry.collect_runs(root,{},progress.small_json)
            self.assertFalse(old)
            self.assertIn("04_evidence/pending",pending)
            dossier(new,"new-run")
            verified,pending,_=registry.collect_runs(root,{},progress.small_json)
            self.assertEqual(verified["new-run"]["availability"],"VERIFIED")
            self.assertEqual(verified["new-run"]["code"]["kind"],"files")
            self.assertNotIn("04_evidence/new-run",pending)
            (new/"runner.py").write_text("changed")
            archived,pending,_=registry.collect_runs(root,{"runs":verified},progress.small_json)
            self.assertEqual(archived["new-run"]["availability"],"UNAVAILABLE")
            self.assertIn("04_evidence/new-run",pending)

    def test_reused_run_id_and_wrong_project_never_become_results(self):
        with tempfile.TemporaryDirectory() as temp:
            root=Path(temp).resolve()
            dossier(root/"a","same")
            dossier(root/"b","same")
            data=dossier(root/"c","ogm")
            data["domain"]="cooperative-perception"
            (root/"c"/registry.RUN_FILE).write_text(json.dumps(data))
            rows,pending,_=registry.collect_runs(root,{},progress.small_json)
            self.assertFalse(rows)
            self.assertEqual(set(pending),{"a","b","c"})

    def test_rejects_evidence_path_escape_and_credentials(self):
        with tempfile.TemporaryDirectory() as temp:
            root=Path(temp).resolve()
            data=dossier(root/"a","local")
            data["evidence"]={"../other.json":"a"*64}
            with self.assertRaises(ValueError):
                registry.parse_run(data,root/"a")
            with self.assertRaises(ValueError):
                registry.safe_text("token: test-secret")

    def test_no_evidence_for_pass_is_unconfirmed(self):
        n=note() | dict(worktree_id="wt",head="a"*40,result="PASS")
        rendered=registry.report({}, {}, [n], {}, [])
        self.assertIn("UNCONFIRMED",rendered)

    def test_sync_skip_is_distinct_from_send_and_does_not_advance_timestamp(self):
        with (
            tempfile.TemporaryDirectory() as temp,
            patch.object(progress,"PRIVATE",Path(temp)),
            patch.object(progress,"read_inputs",return_value={"drive":{}}),
            patch.object(progress,"render",return_value=({"output":"unchanged"},[])),
            patch.object(drive,"sync",return_value=False),
        ):
            path=Path(temp)/"state/health.json"
            progress.write_json(path,{"last_synced":STAMP})
            self.assertEqual(progress.update(True),0)
            status=json.loads(path.read_text(encoding="utf-8"))
            self.assertEqual(status["publication"],"UNCHANGED")
            self.assertEqual(status["last_synced"],STAMP)

    def test_record_run_builds_immutable_manifest_for_external_diagnosis(self):
        with tempfile.TemporaryDirectory() as temp:
            root=Path(temp).resolve()
            result=root/"04_evidence"/"example"
            result.mkdir(parents=True)
            (result/"results.json").write_text("{}")
            (result/"diagnose.py").write_text("fixture = 0")
            descriptor=root/"descriptor.json"
            data=dict(schema="dt-research-run/v1",domain="traffic-digital-twin",
                      run_id="example",task_id="test-task",occurred_at=STAMP,
                      result="OFFLINE",title="Diagnosis",conditions="Fixed",finding="Recorded",
                      verification="Offline only",next_step="Review",
                      evidence_files=["results.json"],code_files=["diagnose.py"])
            descriptor.write_text(json.dumps(data))
            with patch.object(progress,"read_inputs",return_value={"registry":{"data_root":str(root)}}):
                self.assertEqual(progress.record_run(result,descriptor),0)
                self.assertEqual(progress.record_run(result,descriptor),0)
                manifest=progress.small_json(result/registry.RUN_FILE)
                self.assertEqual(manifest["code"]["files"]["diagnose.py"],registry.file_sha(result/"diagnose.py"))
                (result/"diagnose.py").write_text("fixture = 1")
                with self.assertRaises(ValueError):
                    progress.record_run(result,descriptor)
