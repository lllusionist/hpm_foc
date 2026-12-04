"""把 tools/patches/*.py 里的补丁应用到教程 HTML，产出 v2。

原文件 FOC_非线性磁链观测器_公式与代码精读.html 被安全中心单独锁住写入，
所以这里读原文件、写到 _v2.html，原文件保持不动。

补丁格式（每个 patch 是一个 dict）：
    section : section id，限定搜索范围（None 表示全文）
    anchor  : 在该 section 内唯一出现的片段
    where   : "after"  紧跟 anchor 所在代码块之后插入（默认）
              "before" 在 anchor 之前插入
              "raw"    直接在 anchor 本身之后插入，不做代码块包装
    html    : 要插入的 HTML

用法：
    python tools/doc_build.py            # 生成 v2
    python tools/doc_build.py --dry-run  # 只校验锚点
"""
from __future__ import annotations

import importlib.util
import re
import sys
from pathlib import Path

ROOT = Path(r"D:\Desktop\FOC")
SRC = ROOT / "docs" / "FOC_非线性磁链观测器_公式与代码精读.html"
DST = ROOT / "build" / "nfo_tutorial.html"
PATCH_DIR = Path(__file__).resolve().parent / "patches"


def load_patches():
    """按文件名顺序加载 tools/patches/*.py 里的 PATCHES。"""
    mods = sorted(PATCH_DIR.glob("p*.py"))
    out = []
    for path in mods:
        spec = importlib.util.spec_from_file_location(path.stem, path)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        out.extend(getattr(mod, "PATCHES", []))
    return out


def section_ranges(html: str):
    marks = [(m.group(1), m.start())
             for m in re.finditer(r'<section[^>]*id="([^"]*)"', html)]
    ranges = {}
    for i, (name, pos) in enumerate(marks):
        end = marks[i + 1][1] if i + 1 < len(marks) else len(html)
        ranges[name] = (pos, end)
    return ranges


def div_stack(html: str, pos: int):
    """返回 pos 处仍然打开的 div 的 (class, 起始位置)。"""
    stack = []
    for m in re.finditer(r"<(/?)div\b([^>]*)>", html[:pos]):
        if m.group(1) == "/":
            if stack:
                stack.pop()
        else:
            cls = re.search(r'class="([^"]*)"', m.group(2) or "")
            stack.append((cls.group(1) if cls else "", m.start()))
    return stack


def escape_pair(html: str, pos: int) -> int:
    """若 pos 落在 .pair 双栏容器内，把插入点移到该容器之后。"""
    pair_start = None
    for cls, start in reversed(div_stack(html, pos)):
        if "pair" in cls:
            pair_start = start
            break
    if pair_start is None:
        return pos
    depth = 0
    for m in re.finditer(r"<(/?)div\b[^>]*>", html[pair_start:]):
        if m.group(1) == "/":
            depth -= 1
            if depth == 0:
                return pair_start + m.end()
        else:
            depth += 1
    return pos


def apply_reflow(html: str) -> tuple[str, list[str]]:
    """先把章节编号统一（工具来自 tools/reflow_nfo_doc.py），再打补丁。"""
    path = ROOT / "tools" / "reflow_nfo_doc.py"
    if not path.exists():
        return html, ["reflow 跳过：找不到脚本"]
    spec = importlib.util.spec_from_file_location("reflow", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    log = []
    done = 0
    for i, (old, new) in enumerate(mod.build_pairs(), 1):
        c = html.count(old)
        if c != 1:
            log.append(f"reflow #{i} 中止：命中 {c} 次 -> {old[:40]!r}")
            continue
        html = html.replace(old, new)
        done += 1
    log.append(f"reflow 完成：{done} 组编号替换")
    return html, log


def apply_all(html: str, patches) -> tuple[str, list[str]]:
    log = []
    ranges = section_ranges(html)
    for idx, p in enumerate(patches, 1):
        sec = p.get("section")
        anchor = p["anchor"]
        where = p.get("where", "after")
        block = p["html"]

        if sec:
            if sec not in ranges:
                log.append(f"#{idx} 跳过：找不到 section {sec}")
                continue
            lo, hi = ranges[sec]
        else:
            lo, hi = 0, len(html)

        scope = html[lo:hi]
        cnt = scope.count(anchor)
        if cnt != 1:
            log.append(f"#{idx} 中止：{sec or '全文'} 内锚点命中 {cnt} 次 -> {anchor[:48]!r}")
            continue

        pos = lo + scope.index(anchor)

        if where == "before":
            ins = pos
        elif where == "raw":
            ins = pos + len(anchor)
        else:  # after：定位到 anchor 所在的 codebox 结束处
            tail = html.find("</code></pre></div>", pos)
            if tail < 0:
                log.append(f"#{idx} 中止：anchor 之后找不到 codebox 结束标记")
                continue
            ins = tail + len("</code></pre></div>")
            ins = escape_pair(html, ins)

        if block.strip() in html:
            log.append(f"#{idx} 跳过：内容已存在")
            continue

        html = html[:ins] + "\n" + block + "\n" + html[ins:]
        ranges = section_ranges(html)  # 长度变了，重算
        log.append(f"#{idx} ok  {sec or '全文'}  +{len(block)} 字符")
    return html, log


def main():
    dry = "--dry-run" in sys.argv
    html = SRC.read_text(encoding="utf-8")
    html, rlog = apply_reflow(html)
    patches = load_patches()
    out, log = apply_all(html, patches)
    log = rlog + log
    print("\n".join(log))
    print(f"\n补丁 {len(patches)} 条，成功 {sum(' ok ' in l for l in log)} 条")
    if dry:
        print("dry-run：未写入")
        return 0
    if any("中止" in l for l in log):
        print("存在中止项，不写入 v2")
        return 1
    DST.write_text(out, encoding="utf-8")
    print(f"已写入 {DST.name}（{len(out)} 字符）")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
