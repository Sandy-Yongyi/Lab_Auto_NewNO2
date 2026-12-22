# 项目代码规范

- 编写或修改 Python 代码前，读取并遵守仓库根目录的 `.flake8`。以该文件中的当前配置为准。
- 一条语句或表达式能在 `max-line-length` 内写完且满足其他检查规则时，保持单行。保留未涉及代码的原有排版，禁止格式化工具按更短的行长自动拆行。
- 完成修改后，使用 `python -m flake8 --config=.flake8` 检查修改的 Python 文件。若工具不可用，按配置核对改动行的长度，并在交付时说明未运行完整检查。
- 每次 Python 开发任务交付前，自动运行 `python tools/check_pending.py`，对已暂存、未暂存和新增的 Python 文件同时执行上述 flake8 检查和 Pyright 类型检查。修复诊断后重新运行，不通过关闭检查或忽略诊断消除报错。
- 开发工具可单独安装到项目目录，命令为 `python -m pip install --target .venv/code-checks flake8 "pyright[nodejs]"`。
