#!/usr/bin/env python3
"""画面に出す日本語の文字を viewer_main.cpp から集めて、フォントに読み込む文字一覧を書き換える。

viewer_main.cpp の L("日本語", "English") に文字を足したら、ビルドの前にこれを実行する:
    python3 tools/update_ui_chars.py
（実行し忘れると、足した文字が画面で「?」になる）
"""
import pathlib
import re

path = pathlib.Path(__file__).resolve().parent.parent / "src/app/viewer_main.cpp"
src = path.read_text(encoding="utf-8")

chars = set()
for jp in re.findall(r'L\("((?:[^"\\]|\\.)*)"\s*,', src):
    chars.update(c for c in jp if ord(c) > 127)

line = '    "%s";  // UI_CHARS' % "".join(sorted(chars))
new, n = re.subn(r'^    ".*";  // UI_CHARS$', lambda m: line, src, flags=re.M)
assert n == 1, "UI_CHARS の行が見つかりません"
if new != src:
    path.write_text(new, encoding="utf-8")
print(f"{len(chars)} 文字")
