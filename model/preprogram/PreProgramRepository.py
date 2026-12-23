"""同一型号的左右设备分别保存程序，公共参数和步骤在同一事务中更新。"""

import json
import sqlite3
from contextlib import closing
from datetime import datetime, timezone
from pathlib import Path
from typing import Any


Program = dict[str, Any]
ProgramSnapshot = dict[int, dict[int, Program]]


def _validate_key(sn: int, program_number: int) -> None:
    if type(sn) is not int or not 0 <= sn <= 7:
        raise ValueError("预编程设备 SN 必须为 0 到 7 的整数")
    if type(program_number) is not int or program_number <= 0:
        raise ValueError("工件匹配序号必须为正整数")


class PreProgramRepository:
    def __init__(self, database_path: str | Path, *, read_only: bool = False):
        self.database_path = Path(database_path).resolve()
        self.read_only = read_only
        if self.read_only and not self.database_path.exists():
            return
        if not self.read_only:
            self.database_path.parent.mkdir(parents=True, exist_ok=True)
        with closing(self._connect()) as db, db:
            db.execute("BEGIN" if self.read_only else "BEGIN IMMEDIATE")
            tables = {row[0] for row in db.execute("SELECT name FROM sqlite_master WHERE type = 'table'")}
            if tables or self.read_only:
                if db.execute("PRAGMA user_version").fetchone()[0] != 2 or not {"programs", "program_steps"} <= tables:
                    raise ValueError("预编程数据库格式不兼容，需要使用按设备 SN 和工件匹配序号保存的数据库")
                return
            db.execute("""
                CREATE TABLE programs (
                    sn INTEGER NOT NULL CHECK(sn BETWEEN 0 AND 7),
                    program_number INTEGER NOT NULL CHECK(program_number > 0),
                    common_json TEXT NOT NULL,
                    updated_at TEXT NOT NULL,
                    PRIMARY KEY(sn, program_number)
                )
            """)
            db.execute("""
                CREATE TABLE program_steps (
                    sn INTEGER NOT NULL,
                    program_number INTEGER NOT NULL,
                    step_number INTEGER NOT NULL CHECK(step_number > 0),
                    data_json TEXT NOT NULL,
                    PRIMARY KEY(sn, program_number, step_number),
                    FOREIGN KEY(sn, program_number) REFERENCES programs(sn, program_number) ON DELETE CASCADE
                )
            """)
            db.execute("PRAGMA user_version = 2")

    def _connect(self) -> sqlite3.Connection:
        if self.read_only:
            return sqlite3.connect(self.database_path.as_uri() + "?mode=ro", uri=True)
        return sqlite3.connect(self.database_path)

    def save_program(self, sn: int, program_number: int, program: Program) -> None:
        if self.read_only:
            raise PermissionError("预览模式下预编程参数只读")
        _validate_key(sn, program_number)
        if not isinstance(program.get("common"), dict) or not isinstance(program.get("steps"), list):
            raise ValueError("程序必须包含公共参数和轨迹步骤列表")
        common_json = json.dumps(program["common"], ensure_ascii=False, allow_nan=False)
        rows = []
        for step in program["steps"]:
            if not isinstance(step, dict) or type(step.get("step_number")) is not int or step["step_number"] <= 0:
                raise ValueError("轨迹步骤号必须为正整数")
            rows.append((sn, program_number, step["step_number"], json.dumps(step, ensure_ascii=False, allow_nan=False)))
        with closing(self._connect()) as db, db:
            db.execute("PRAGMA foreign_keys = ON")
            db.execute("""
                INSERT INTO programs(sn, program_number, common_json, updated_at) VALUES(?, ?, ?, ?)
                ON CONFLICT(sn, program_number) DO UPDATE SET common_json = excluded.common_json, updated_at = excluded.updated_at
            """, (sn, program_number, common_json, datetime.now(timezone.utc).isoformat()))
            db.execute("DELETE FROM program_steps WHERE sn = ? AND program_number = ?", (sn, program_number))
            db.executemany("INSERT INTO program_steps(sn, program_number, step_number, data_json) VALUES(?, ?, ?, ?)", rows)

    def load_program(self, sn: int, program_number: int) -> Program | None:
        _validate_key(sn, program_number)
        return self._read_programs((sn, program_number)).get(sn, {}).get(program_number)

    def load_all(self) -> ProgramSnapshot:
        return self._read_programs()

    def _read_programs(self, key: tuple[int, int] | None = None) -> ProgramSnapshot:
        if self.read_only and not self.database_path.exists():
            return {}
        # 单次查询可保证运行快照中的公共参数和步骤来自同一个数据库版本。
        query = """
            SELECT p.sn, p.program_number, p.common_json, s.data_json
            FROM programs p LEFT JOIN program_steps s USING (sn, program_number)
        """
        if key is not None:
            query += " WHERE p.sn = ? AND p.program_number = ?"
        query += " ORDER BY p.sn, p.program_number, s.step_number"
        result: ProgramSnapshot = {}
        with closing(self._connect()) as db:
            for sn, number, common_json, step_json in db.execute(query, key or ()):
                programs = result.setdefault(sn, {})
                if number not in programs:
                    programs[number] = {"common": json.loads(common_json), "steps": []}
                if step_json is not None:
                    programs[number]["steps"].append(json.loads(step_json))
        return result
