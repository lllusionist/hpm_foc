"""把教程 HTML 的某一节导出成便于阅读的纯文本（正文 + 代码块原文）。

用法：
    python tools/doc_extract.py lesson-nfo
    python tools/doc_extract.py lesson-duty lesson-pll
"""
import re
import sys
from pathlib import Path

DOC = Path(r"D:\Desktop\FOC\docs\FOC_非线性磁链观测器_公式与代码精读.html")

CSS_BLOCK = re.compile(r"<style>.*?</style>", re.S)


def sections(html: str):
    """返回 [(id, start, end)]，end 为下一个 section 起点或 </article>。"""
    marks = [(m.group(1), m.start())
             for m in re.finditer(r'<section[^>]*id="([^"]*)"', html)]
    out = []
    for i, (name, pos) in enumerate(marks):
        end = marks[i + 1][1] if i + 1 < len(marks) else len(html)
        out.append((name, pos, end))
    return out


def to_text(frag: str) -> str:
    frag = re.sub(r"<span class=\"ln\"[^>]*>(.*?)</span>", r"\1 ", frag)
    frag = re.sub(r"<br\s*/?>", "\n", frag)
    frag = re.sub(r"</(p|li|h2|h3|h4|tr|div|section|details|summary|pre)>", "\n", frag)
    frag = re.sub(r"<[^>]+>", "", frag)
    frag = frag.replace("&gt;", ">").replace("&lt;", "<").replace("&amp;", "&")
    frag = frag.replace("&nbsp;", " ").replace("&quot;", '"')
    frag = re.sub(r"\n{3,}", "\n\n", frag)
    return "\n".join(line.rstrip() for line in frag.splitlines())


def main(names):
    html = DOC.read_text(encoding="utf-8")
    html = CSS_BLOCK.sub("", html)
    index = {n: (s, e) for n, s, e in sections(html)}
    for name in names:
        if name not in index:
            print(f"!! 未找到 section id={name}")
            continue
        s, e = index[name]
        # 第一个 </section> 之前的片段
        frag = html[s:e]
        cut = frag.find("</section>")
        if cut > 0:
            frag = frag[:cut]
        print("=" * 78)
        print(f"### {name}   ({len(frag)} chars)")
        print("=" * 78)
        print(to_text(frag))


if __name__ == "__main__":
    main(sys.argv[1:] or ["lesson-start"])
