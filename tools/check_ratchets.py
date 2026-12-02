#!/usr/bin/env python3
"""Ratchets on the C# sources: numbers that may only go DOWN.

Four rules, each measured from src/ and held against build/ratchets.json:

1.  SIZE. A C# file of src/ is at most `file_lines_ceiling` lines, a method (constructor,
    operator, property accessor) at most `method_lines_ceiling`. A file or a method already
    above its ceiling has its own ceiling, at its size of the day it entered the file: it may
    shrink, never grow.

2.  DOCUMENTED. Every public kRPC member ([KRPCProcedure], [KRPCProperty]) carries a
    /// <summary>, the text kRPC serves to help(). The members without one are named in
    the budget; the list may only shrink.

3.  LIST, NEVER ARRAY. No kRPC member declares an array return type (byte[] excepted: it
    is kRPC's `bytes` scalar), and no kRPC member body returns an array (`return new T[...]`,
    `return x.ToArray ()`). The rule of the bridge: return a List. Offenders are named in the
    budget, which may only shrink.

4.  EVERY LAYOUT IN THE GOLDEN. Every layout the sources declare (conn.bridge.layout_v1) is in
    build/replay/layouts_golden.txt, the append-only record of every published layout and its
    sections. A layout missing from it is named in the budget; the list may only shrink (empty).

A ratchet is TIGHT: when a number goes down, its ceiling goes down in the same commit
(otherwise the margin left behind lets the next change put back, silently, what was just
taken out). The check fails on a ceiling above its measure and on a named exception that no
longer applies, and says which line of the budget to change. `--write` does that for you:
it lowers every ceiling to its measure and drops the stale names, and refuses when anything
would RISE or a new name would enter (that is a change of the rule, made by hand, in review).

Run:  python tools/check_ratchets.py            check (build.cmd verify, CI)
      python tools/check_ratchets.py --show     the measure, largest first
      python tools/check_ratchets.py --write    lower the budget to the measure
Exit: 0 when every ratchet holds.

Pure static analysis of the text: nothing is compiled, KSP is not needed.
"""

import argparse
import glob
import io
import json
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BUDGET = os.path.join(ROOT, "build", "ratchets.json")
GOLDEN = os.path.join(ROOT, "build", "replay", "layouts_golden.txt")


# ----------------------------------------------------------------------- lexing

def blank_code(src):
    """The source with every comment, string and char literal replaced by spaces (newlines kept),
    so that braces, parentheses and keywords can be counted on what is left. Handles //, /* */,
    "..." with escapes, @"..." (with ""), $"..." and $@"..." whose {holes} may hold strings of
    their own, and 'c' literals."""
    out = list(src)
    n = len(src)

    def blank(a, b):
        for k in range(a, b):
            if out[k] != "\n":
                out[k] = " "

    def string_end(i):
        """i at the first character of a string literal (its prefix included); returns the index
        after the closing quote."""
        verbatim = interpolated = False
        while src[i] in "@$":
            verbatim |= src[i] == "@"
            interpolated |= src[i] == "$"
            i += 1
        i += 1  # the opening quote
        while i < n:
            c = src[i]
            if c == "\\" and not verbatim:
                i += 2
                continue
            if c == '"':
                if verbatim and i + 1 < n and src[i + 1] == '"':
                    i += 2
                    continue
                return i + 1
            if interpolated and c == "{":
                if i + 1 < n and src[i + 1] == "{":
                    i += 2
                    continue
                i = hole_end(i + 1)
                continue
            if c == "\n" and not verbatim:
                return i        # unterminated: stop at the line
            i += 1
        return n

    def hole_end(i):
        """i just after the { of an interpolation hole; returns the index after its }."""
        depth = 1
        while i < n and depth:
            c = src[i]
            if c == '"' or (c in "@$" and i + 1 < n and src[i + 1] in '"@$'):
                i = string_end(i)
                continue
            if c == "'":
                i = char_end(i)
                continue
            if c == "{":
                depth += 1
            elif c == "}":
                depth -= 1
            i += 1
        return i

    def char_end(i):
        j = i + 1
        if j < n and src[j] == "\\":
            j += 2
        else:
            j += 1
        while j < n and src[j] != "'" and src[j] != "\n":
            j += 1
        return j + 1

    i = 0
    while i < n:
        c = src[i]
        if c == "/" and i + 1 < n and src[i + 1] == "/":
            j = src.find("\n", i)
            j = n if j < 0 else j
            blank(i, j)
            i = j
        elif c == "/" and i + 1 < n and src[i + 1] == "*":
            j = src.find("*/", i + 2)
            j = n if j < 0 else j + 2
            blank(i, j)
            i = j
        elif c == '"' or (c in "@$" and i + 1 < n and src[i + 1] in '"@$'
                          and (src[i + 1] == '"' or (i + 2 < n and src[i + 2] == '"'))):
            j = string_end(i)
            blank(i, j)
            i = j
        elif c == "'":
            j = char_end(i)
            blank(i, j)
            i = j
        else:
            i += 1
    return "".join(out)


# ----------------------------------------------------------------------- members

TYPE_DECL = re.compile(r"\b(class|struct|interface|enum|namespace|record)\s+([A-Za-z_][\w.]*)")
ACCESSOR = re.compile(r"^(get|set|init|add|remove)$")


def _strip_attributes(header):
    """(the header without its leading [Attribute(...)] groups, the offset where it starts)."""
    k = 0
    while True:
        while k < len(header) and header[k].isspace():
            k += 1
        if k >= len(header) or header[k] != "[":
            return header[k:], k
        depth = 0
        for j in range(k, len(header)):
            if header[j] == "[":
                depth += 1
            elif header[j] == "]":
                depth -= 1
                if depth == 0:
                    k = j + 1
                    break
        else:
            return header[k:], k


def _top_level_assignment(header):
    """True when the header has an `=` outside () and [] that is not part of =>, ==, <=, >=, !=
    or a compound assignment: a field or property initializer, not a method."""
    depth = 0
    for k, c in enumerate(header):
        if c in "([":
            depth += 1
        elif c in ")]":
            depth = max(0, depth - 1)
        elif c == "=" and depth == 0:
            prev = header[k - 1] if k else ""
            nxt = header[k + 1] if k + 1 < len(header) else ""
            if nxt in "=>" or prev in "=<>!+-*/%&|^?":
                continue
            return True
    return False


def methods(src):
    """[(qualified name, first line, last line, body start, body end)] of every method,
    constructor, operator and property accessor of `src` (C#), local functions and lambdas
    counted inside their method. Lines are 1-based."""
    code = blank_code(src)
    found = []
    stack = []          # (kind, name, header start)
    last = 0            # index after the last ; { }
    line_at = [0] * (len(code) + 1)
    line = 1
    for k, c in enumerate(code):
        line_at[k] = line
        if c == "\n":
            line += 1
    line_at[len(code)] = line

    for k, c in enumerate(code):
        if c == ";":
            last = k + 1
        elif c == "{":
            header, offset = _strip_attributes(code[last:k])
            hs = last + offset if header.strip() else k
            parent = stack[-1] if stack else ("ns", "", 0)
            m = TYPE_DECL.search(header)
            if m and "(" not in header[:m.start()]:
                kind, name = "type", m.group(2)
            elif parent[0] == "type" and "(" in header and not _top_level_assignment(header):
                before = header[:header.index("(")].split()
                name = before[-1] if before else "?"
                if len(before) >= 2 and before[-2] == "operator":
                    name = "operator " + name
                kind = "method"
            elif parent[0] == "type":
                words = header.split()
                kind, name = "member", (words[-1] if words else "?")
            elif parent[0] == "member" and ACCESSOR.match(header.strip()):
                kind, name = "method", parent[1] + "." + header.strip()
            else:
                kind, name = "block", ""
            stack.append((kind, name, hs))
            last = k + 1
        elif c == "}":
            if stack:
                kind, name, hs = stack.pop()
                if kind == "method":
                    types = [n for (kd, n, _h) in stack if kd == "type"]
                    owner = types[-1] if types else "?"
                    found.append((owner + "." + name, line_at[hs], line_at[k], hs, k))
            last = k + 1
    return found


# ----------------------------------------------------------------------- kRPC members

KRPC_MEMBER = re.compile(
    r"\[KRPC(Property|Procedure)[^\]]*\]\s*\n\s*"
    r"public static ([\w<>,\.\[\]\s]+?)\s+(\w+)\s*(?:\(|\{|$|\n)",
    re.MULTILINE)
SERVICE = re.compile(r'\[KRPCService\s*\(\s*Name\s*=\s*"([^"]+)"')
STATIC_CLASS = re.compile(r"public\s+static\s+(?:partial\s+)?class\s+(\w+)")


def krpc_members(sources):
    """[(service, member, return type, path, attribute index, doc text)] for every public kRPC
    member of every source, partial classes resolved to their service."""
    partial = {}
    for path, src in sources.items():
        svc = SERVICE.search(src)
        if svc:
            cls = STATIC_CLASS.search(src[svc.end():])
            if cls:
                partial[cls.group(1)] = svc.group(1)
    out = []
    for path, src in sources.items():
        svc = SERVICE.search(src)
        name = svc.group(1) if svc else None
        if name is None:
            cls = re.search(r"public\s+static\s+partial\s+class\s+(\w+)", src)
            name = partial.get(cls.group(1)) if cls else None
        if name is None or name == "Template":
            continue
        for m in KRPC_MEMBER.finditer(src):
            # the /// block right above the attribute (other attributes may sit between)
            above = src[:m.start()].rstrip().split("\n")
            doc = []
            for line in reversed(above):
                s = line.strip()
                if s.startswith("///"):
                    doc.append(s[3:])
                elif s.startswith("[") and s.endswith("]") and not doc:
                    continue
                else:
                    break
            out.append((name, m.group(3), " ".join(m.group(2).split()), path, m.start(),
                        "\n".join(reversed(doc))))
    return out


def rel(path):
    return os.path.relpath(path, ROOT).replace("\\", "/")


def undocumented(members):
    return sorted({"%s.%s" % (svc, member) for (svc, member, _t, _p, _i, doc) in members
                   if "<summary>" not in doc or not re.sub(r"<[^>]+>", "", doc).strip()})


ARRAY_RETURN = re.compile(r"\breturn\s+(new\s+[\w.<>]+\s*\[|[^;]*\.ToArray\s*\(\s*\)\s*;)")


def array_returns(members, sources):
    """kRPC members declaring an array type, or returning an array from their own body."""
    bad = set()
    bodies, codes = {}, {}
    for (svc, member, rtype, path, index, _doc) in members:
        key = "%s.%s" % (svc, member)
        if rtype == "byte[]":
            continue            # kRPC's bytes scalar, not a collection
        if rtype.endswith("[]"):
            bad.add(key)
            continue
        if path not in bodies:
            bodies[path] = methods(sources[path])
            codes[path] = blank_code(sources[path])
        code = codes[path]
        # the member's own body: the method of that name, or every accessor of that property,
        # between its attribute and the next kRPC member of the file
        following = [i for (_s, _m, _t, p, i, _d) in members if p == path and i > index]
        stop = min(following) if following else len(code)
        for (q, _a, _b, hs, end) in bodies[path]:
            if index <= hs < stop and (q.endswith("." + member) or ("." + member + ".") in q):
                if ARRAY_RETURN.search(code[hs:end + 1]):
                    bad.add(key)
    return sorted(bad)


# ----------------------------------------------------------------------- layouts

LAYOUT_CALL = re.compile(r"(?:\bLayoutRegistry\.Declare|(?<![\w.])L)\s*\(\s*([^,()]+?)\s*,")
LAYOUT_CONST = re.compile(r"const\s+string\s+(\w*Layout(?:Name)?)\s*=\s*\"([^\"]+)\"")
STRING_CONST = re.compile(r"const\s+string\s+(\w+)\s*=\s*\"([^\"]+)\"")


def declared_layouts(sources):
    """Every layout name the sources declare: the first argument of LayoutRegistry.Declare and of
    the plugins' L(...) helpers (a literal or a string constant), and every string constant named
    *Layout / *LayoutName (the tower declares through reflection, by those constants)."""
    consts = {}
    for src in sources.values():
        for m in STRING_CONST.finditer(src):
            consts.setdefault(m.group(1), m.group(2))
    names, unresolved = set(), set()
    for path, src in sources.items():
        if rel(path).endswith("Core/LayoutRegistry.cs"):
            continue
        for m in LAYOUT_CALL.finditer(src):
            arg = m.group(1).strip()
            if arg.startswith('"') and arg.endswith('"'):
                names.add(arg[1:-1])
            elif re.match(r"^[A-Za-z_][\w.]*$", arg):
                last = arg.split(".")[-1]
                if last == "name":
                    continue        # the helper's own parameter
                if last in consts:
                    names.add(consts[last])
                else:
                    unresolved.add("%s: %s" % (rel(path), arg))
            elif arg.startswith("string "):
                continue            # the helper's declaration
            else:
                unresolved.add("%s: %s" % (rel(path), arg))
        for m in LAYOUT_CONST.finditer(src):
            names.add(m.group(2))
    return names, unresolved


def golden_layouts():
    names = set()
    with io.open(GOLDEN, encoding="utf-8") as f:
        for line in f:
            cells = line.rstrip("\n").split("\t")
            if cells[0] == "layout":
                names.add(cells[1])
    return names


# ----------------------------------------------------------------------- the measure

def read_sources():
    paths = sorted(glob.glob(os.path.join(ROOT, "src", "**", "*.cs"), recursive=True))
    sources = {}
    for p in paths:
        with io.open(p, encoding="utf-8") as f:
            sources[p] = f.read()
    return sources


def measure(sources=None):
    sources = read_sources() if sources is None else sources
    files = {rel(p): len(src.splitlines()) for p, src in sources.items()}
    meths = {}
    for p, src in sources.items():
        for (q, a, b, _hs, _e) in methods(src):
            key = "%s::%s" % (rel(p), q)
            meths[key] = max(meths.get(key, 0), b - a + 1)
    members = krpc_members(sources)
    layouts, unresolved = declared_layouts(sources)
    return {
        "files": files,
        "methods": meths,
        "krpc_members": len(members),
        "undocumented_krpc": undocumented(members),
        "array_returns": array_returns(members, sources),
        "layouts": sorted(layouts),
        "layouts_outside_golden": sorted(layouts - golden_layouts()),
        "unresolved_layouts": sorted(unresolved),
    }


def load_budget(path=BUDGET):
    with io.open(path, encoding="utf-8") as f:
        return json.load(f)


def check(m, budget):
    """Problems of measure `m` against `budget` (empty when every ratchet holds)."""
    problems = []
    for what, ceiling_key, measured in (("file", "file_lines_ceiling", m["files"]),
                                        ("method", "method_lines_ceiling", m["methods"])):
        ceiling = budget[ceiling_key]
        own = budget["files" if what == "file" else "methods"]
        for key, lines in sorted(measured.items()):
            limit = own.get(key, ceiling)
            if lines > limit:
                problems.append("%s %s: %d lines, ceiling %d - take lines OUT (a ceiling never rises)"
                                % (what, key, lines, limit))
        for key, limit in sorted(own.items()):
            if key not in measured:
                problems.append("%s %s: in the budget but gone - remove its line" % (what, key))
            elif measured[key] <= ceiling:
                problems.append("%s %s: %d lines, under the common ceiling %d - remove its line"
                                % (what, key, measured[key], ceiling))
            elif measured[key] < limit:
                problems.append("%s %s: %d lines, ceiling %d - LOWER the ceiling to %d (tight ratchet)"
                                % (what, key, measured[key], limit, measured[key]))
    for key, rule in (("undocumented_krpc", "a kRPC member without a /// <summary>"),
                      ("array_returns", "a kRPC member returning an array (return a List)"),
                      ("layouts_outside_golden", "a declared layout missing from build/replay/layouts_golden.txt")):
        allowed = set(budget[key])
        for name in m[key]:
            if name not in allowed:
                problems.append("%s: %s - new, refused" % (name, rule))
        for name in sorted(allowed - set(m[key])):
            problems.append("%s: named in %s but no longer %s - remove it" % (name, key, rule.split(" ", 1)[1]))
    for u in m["unresolved_layouts"]:
        problems.append("layout name not resolved statically: %s (use a literal or a const string)" % u)
    return problems


def lowered(m, budget):
    """The budget lowered to the measure, or (None, reasons) when that would raise anything."""
    refused = []
    new = dict(budget)
    for what, ceiling_key in (("files", "file_lines_ceiling"), ("methods", "method_lines_ceiling")):
        ceiling = budget[ceiling_key]
        own = {}
        for key, lines in m[what].items():
            if lines <= ceiling:
                continue
            limit = budget[what].get(key)
            if limit is None or lines > limit:
                refused.append("%s %s: %d lines, ceiling %s" % (what, key, lines, limit if limit else ceiling))
                continue
            own[key] = lines
        new[what] = dict(sorted(own.items()))
    for key in ("undocumented_krpc", "array_returns", "layouts_outside_golden"):
        extra = sorted(set(m[key]) - set(budget[key]))
        if extra:
            refused.append("%s would gain %s" % (key, ", ".join(extra)))
        new[key] = sorted(set(m[key]) & set(budget[key]))
    return (None, refused) if refused else (new, [])


def write_budget(budget, path=BUDGET):
    with io.open(path, "w", encoding="utf-8", newline="\n") as f:
        json.dump(budget, f, indent=2, ensure_ascii=False)
        f.write("\n")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--show", action="store_true", help="print the measure, largest first")
    parser.add_argument("--write", action="store_true",
                        help="lower build/ratchets.json to the measure (refused when anything would rise)")
    args = parser.parse_args(argv)

    m = measure()
    budget = load_budget()
    if args.show:
        print("files over %d lines:" % budget["file_lines_ceiling"])
        for k, v in sorted(m["files"].items(), key=lambda kv: -kv[1]):
            if v > budget["file_lines_ceiling"]:
                print("  %6d  %s" % (v, k))
        print("methods over %d lines:" % budget["method_lines_ceiling"])
        for k, v in sorted(m["methods"].items(), key=lambda kv: -kv[1]):
            if v > budget["method_lines_ceiling"]:
                print("  %6d  %s" % (v, k))
        for key in ("undocumented_krpc", "array_returns", "layouts_outside_golden", "unresolved_layouts"):
            print("%s: %d %s" % (key, len(m[key]), ", ".join(m[key])))
    if args.write:
        new, refused = lowered(m, budget)
        if new is None:
            print("REFUSED - the budget only goes down; raise nothing by tool:")
            for r in refused:
                print("  " + r)
            return 1
        write_budget(new)
        print("budget written: %s" % rel(BUDGET))
        budget = new

    problems = check(m, budget)
    print("C# files: %d (%d over %d lines); methods: %d (%d over %d lines)"
          % (len(m["files"]), len(budget["files"]), budget["file_lines_ceiling"],
             len(m["methods"]), len(budget["methods"]), budget["method_lines_ceiling"]))
    print("kRPC members: %d, without <summary>: %d; array returns: %d; layouts declared: %d, "
          "outside the golden: %d"
          % (m["krpc_members"], len(m["undocumented_krpc"]), len(m["array_returns"]),
             len(m["layouts"]), len(m["layouts_outside_golden"])))
    if problems:
        print()
        print("%d ratchet problem(s):" % len(problems))
        for p in problems:
            print("  " + p)
        return 1
    print("OK - every ratchet holds.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
