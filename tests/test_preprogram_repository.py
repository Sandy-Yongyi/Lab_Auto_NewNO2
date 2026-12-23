import sqlite3
import unittest
from contextlib import closing
from pathlib import Path
from tempfile import TemporaryDirectory

from model.preprogram.PreProgramRepository import PreProgramRepository


class PreProgramRepositoryTests(unittest.TestCase):
    def setUp(self):
        self.path = Path(self.enterContext(TemporaryDirectory())) / "预编程" / "PreProgram.db"

    def test_saved_changes_are_isolated_by_sn_and_number_and_leave_startup_snapshot_intact(self):
        repo = PreProgramRepository(self.path)
        self.assertEqual({}, repo.load_all())
        self.assertIsNone(repo.load_program(1, 3))
        for sn in range(8):
            repo.save_program(sn, 3, {"common": {"name": f"设备 {sn}"}, "steps": [{"step_number": 2}, {"step_number": 1}]})
        repo.save_program(1, 4, {"common": {}, "steps": []})
        startup = repo.load_all()
        self.assertEqual([1, 2], [step["step_number"] for step in startup[1][3]["steps"]])
        edited = {"common": {"name": "新参数"}, "steps": [{"step_number": 1, "axes": {"r2": 10}}]}
        repo.save_program(1, 3, edited)
        restarted = PreProgramRepository(self.path)
        self.assertEqual(edited, restarted.load_program(1, 3))
        self.assertEqual("设备 1", startup[1][3]["common"]["name"])
        self.assertEqual(2, len(startup[1][3]["steps"]))
        self.assertEqual(startup[5][3], restarted.load_program(5, 3))
        self.assertEqual(startup[1][4], restarted.load_program(1, 4))
        self.assertEqual(set(range(8)), set(restarted.load_all()))

    def test_failed_whole_program_update_rolls_back_common_and_steps(self):
        repo = PreProgramRepository(self.path)
        original = {"common": {"speed": 1}, "steps": [{"step_number": 1}]}
        repo.save_program(2, 1, original)
        with self.assertRaises(sqlite3.IntegrityError):
            repo.save_program(2, 1, {"common": {"speed": 2}, "steps": [{"step_number": 2}, {"step_number": 2}]})
        self.assertEqual(original, repo.load_program(2, 1))

    def test_preview_does_not_create_or_write_data(self):
        preview = PreProgramRepository(self.path, read_only=True)
        self.assertEqual({}, preview.load_all())
        self.assertFalse(self.path.parent.exists())
        program = {"common": {}, "steps": []}
        PreProgramRepository(self.path).save_program(1, 1, program)
        preview = PreProgramRepository(self.path, read_only=True)
        self.assertEqual(program, preview.load_program(1, 1))
        with self.assertRaises(PermissionError):
            preview.save_program(1, 1, program)

    def test_legacy_database_rejected_without_modification(self):
        self.path.parent.mkdir()
        with closing(sqlite3.connect(self.path)) as db, db:
            db.execute("CREATE TABLE programs (device_type TEXT, program_number INTEGER)")
            db.execute("INSERT INTO programs VALUES ('front_xn_side', 1)")
        before = self.path.read_bytes()
        with self.assertRaisesRegex(ValueError, "格式不兼容"):
            PreProgramRepository(self.path)
        self.assertEqual(before, self.path.read_bytes())

    def test_rejects_invalid_program_keys(self):
        repo = PreProgramRepository(self.path)
        for sn, number in ((-1, 1), (8, 1), (2, 0), (3, -1), (True, 1), (0, True)):
            with self.subTest(sn=sn, number=number), self.assertRaises(ValueError):
                repo.save_program(sn, number, {"common": {}, "steps": []})
        self.assertEqual({}, repo.load_all())
