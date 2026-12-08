#!/usr/bin/env python3
"""Parse a kernel build log and emit a deduplicated list of problematic files.

Reads the build log (default: build.log), extracts every `error:` / `fatal
error:` / `undefined reference` / `make *** [...] Error N` occurrence, and
writes:
  - problem-files.txt   : sorted list of files with an error count
  - build-errors.txt    : every matched error line, verbatim
Also prints a compact report and renders a Markdown table to
$GITHUB_STEP_SUMMARY when available.
"""
import os
import re
import sys
from collections import OrderedDict

LOG = sys.argv[1] if len(sys.argv) > 1 else "build.log"

# file.c:123:5: error: ...    (also fatal error, and bare column-less forms)
ERR_RE = re.compile(
    r'(?P<file>[A-Za-z0-9_./@+-]+\.(?:c|h|S|s|cpp|cc))'
    r'(?::(?P<line>\d+))?(?::(?P<col>\d+))?'
    r':\s*(?:fatal error|error):'
)
# path/foo.o:(.text+0x123): undefined reference to `sym'
UNDEF_RE = re.compile(
    r'(?P<file>[A-Za-z0-9_./@+-]+\.o):'
    r'(?:\([^)]*\))?:?\s*undefined reference to'
)
# make[2]: *** [drivers/foo/bar.o] Error 1
MAKE_RE = re.compile(r'\*\*\*\s*\[(?P<file>[^\]]+)\]\s*Error\s+\d+')


def human(path):
    # object files -> likely source sibling; keep as-is but strip leading ./
    return path[2:] if path.startswith("./") else path


def main():
    try:
        with open(LOG, "r", errors="replace") as f:
            lines = f.readlines()
    except FileNotFoundError:
        print("report_problems: %s not found" % LOG)
        return 1

    counts = OrderedDict()
    error_lines = []

    for ln in lines:
        matched = False
        for pat in (ERR_RE, UNDEF_RE, MAKE_RE):
            m = pat.search(ln)
            if m:
                fp = human(m.group("file"))
                counts[fp] = counts.get(fp, 0) + 1
                matched = True
                break
        if matched:
            error_lines.append(ln.rstrip("\n"))

    # sort by count desc, then path
    ordered = sorted(counts.items(), key=lambda kv: (-kv[1], kv[0]))

    with open("problem-files.txt", "w") as f:
        f.write("# %d problematic file(s), %d error line(s)\n"
                % (len(ordered), len(error_lines)))
        for fp, n in ordered:
            f.write("%4d  %s\n" % (n, fp))

    with open("build-errors.txt", "w") as f:
        f.write("\n".join(error_lines))
        if error_lines:
            f.write("\n")

    print("==========================================================")
    print("BUILD PROBLEM REPORT")
    print("  total error lines : %d" % len(error_lines))
    print("  problematic files : %d" % len(ordered))
    print("----------------------------------------------------------")
    for fp, n in ordered:
        print("  %4d  %s" % (n, fp))
    if not ordered:
        print("  (no errors detected in %s)" % LOG)
    print("==========================================================")

    summary = os.environ.get("GITHUB_STEP_SUMMARY")
    if summary:
        with open(summary, "a") as f:
            f.write("\n### Build problem report\n\n")
            f.write("**%d** error line(s) across **%d** file(s).\n\n"
                    % (len(error_lines), len(ordered)))
            if ordered:
                f.write("| errors | file |\n|---|---|\n")
                for fp, n in ordered:
                    f.write("| %d | `%s` |\n" % (n, fp))
            else:
                f.write("No compiler/linker errors detected.\n")
            if error_lines:
                f.write("\n<details><summary>First 40 error lines</summary>\n\n")
                f.write("```\n")
                f.write("\n".join(error_lines[:40]))
                f.write("\n```\n</details>\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
