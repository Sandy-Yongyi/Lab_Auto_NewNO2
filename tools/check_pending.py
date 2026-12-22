"""Check staged, modified and untracked Python files using the current working tree."""

import os
import subprocess
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


def _git_files(*args: str) -> set[str]:
    command = ["git", "-c", f"safe.directory={ROOT.as_posix()}", *args, "-z", "--", "*.py"]
    output = subprocess.check_output(command, cwd=ROOT).decode("utf-8")
    return {name for name in output.split("\0") if name and (ROOT / name).is_file()}


def main() -> int:
    staged = _git_files("diff", "--cached", "--name-only", "--diff-filter=ACMRT")
    paths = sorted(staged | _git_files("ls-files", "--modified", "--others", "--exclude-standard"))
    if not paths:
        print("没有待检查的 Python 文件。")
        return 0

    env = os.environ.copy()
    tools = ROOT / ".venv" / "code-checks"
    if tools.is_dir():
        env["PYTHONPATH"] = os.pathsep.join(filter(None, (str(tools), env.get("PYTHONPATH"))))
    failed = False
    for checker, options in (("flake8", ["--config=.flake8"]), ("pyright", ["--pythonpath", sys.executable])):
        print(f"{checker} 正在检查 {len(paths)} 个 Python 文件", flush=True)
        result = subprocess.run([sys.executable, "-m", checker, *options, *paths], cwd=ROOT, env=env)
        if result.returncode:
            failed = True
    return int(failed)


if __name__ == "__main__":
    raise SystemExit(main())
