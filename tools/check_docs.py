#!/usr/bin/env python3
"""Check the C# sources against the service pages (docs/services/, indexed by docs/API.md),
and check the XML docs against the rules the kRPC Python client actually applies.

Four things are verified, and each one has cost somebody a debugging session somewhere:

1.  Every kRPC member declared in C# is catalogued in a member table ("| Member |") of a
    service page of its kRPC service, and every member a table catalogues really exists.
    Documentation that quietly drifts from the code is worse than none, because a reader
    has no way to tell which half is wrong. Since the reference is one page per service
    under docs/services/: each page names its kRPC service on a "**kRPC service:**" line,
    carries the card ("## At a glance": what it does, procedures, writes in game, layouts,
    born-closed flags, refusals, Python, tests), is linked from docs/API.md (the index) and
    from the mkdocs nav, and every relative link of the reference resolves, anchors included.

2.  No illegal type appears in a service signature. kRPC scans every loaded assembly at
    server start and ONE bad signature disables the entire server - every service, not
    just the offending one. build/scan catches this properly by running kRPC's own
    scanner, but that needs a KSP install; this is the cheap subset that runs in CI.

3.  Every file that states a version states the same one - CHANGELOG, the KSP-AVC
    .version, and each AssemblyInfo - and each plugin's KSPAssemblyDependency matches the
    Core's KSPAssembly. Drift means CKAN and KSP-AVC contradict each other in public, or
    KSP silently skips a plugin.

4.  The XML doc comments parse under the client's rules. Malformed XML or an unresolvable
    cref throws during kRPC's scan, which also takes the server down, and a bare
    <item> without a <description> raises IndexError inside the Python client.

Run:  python tools/check_docs.py
Exit: 0 if everything agrees.
"""

import io
import json
import os
import re
import sys
import glob
import xml.etree.ElementTree as ET

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# kRPC's own casing rules, from client/python/krpc/utils.py. Applied in this order.
def snake(name):
    s = re.sub(r"(.)_", r"\1__", name)
    s = re.sub(r"([a-z0-9])([A-Z])", r"\1_\2", s)
    s = re.sub(r"([A-Z]+)([A-Z][a-z0-9])", r"\1_\2", s)
    return s.lower()


# Types kRPC will accept in a signature. From KRPC.Service.TypeUtils.IsAValidType.
VALUE_TYPES = {
    "void", "bool", "int", "long", "uint", "ulong", "float", "double", "string", "byte[]",
}
COLLECTIONS = ("IList<", "IDictionary<", "HashSet<", "List<", "Dictionary<", "Tuple<")
MESSAGE_TYPES = {"KRPC.Service.Messages.Event"}

# Dictionary KEYS are further restricted - notably double and float are not allowed.
VALID_KEY_TYPES = {"int", "long", "uint", "ulong", "bool", "string"}

# Types that compile fine and then kill the kRPC server.
BANNED = {
    "Vector3", "Vector3d", "Quaternion", "Guid", "DateTime", "object", "byte", "short",
    "char", "decimal", "IEnumerable", "ISet", "ValueTuple",
}


def parse_sources():
    """Every kRPC member declared in src/, as {service: {py_name: (kind, type)}}."""
    services = {}
    member_re = re.compile(
        r"\[KRPC(Property|Procedure)[^\]]*\]\s*\n\s*"
        r"public static ([\w<>,\.\[\]\s]+?)\s+(\w+)\s*(?:\(([^)]*)\))?\s*(?:\{|$|\n)",
        re.MULTILINE,
    )

    paths = sorted(glob.glob(os.path.join(ROOT, "src", "**", "*.cs"), recursive=True))
    sources = {path: io.open(path, encoding="utf-8").read() for path in paths}

    # Attributes applied to one part of a partial class belong to the combined type.
    # Discover that relationship first so RPC members may live in a focused second file
    # without disappearing from documentation and signature checks.
    partial_services = {}
    for path, src in sources.items():
        svc = re.search(r'\[KRPCService\s*\(\s*Name\s*=\s*"([^"]+)"', src)
        if not svc:
            continue
        name = svc.group(1)
        cls = re.search(r'public\s+static\s+(?:partial\s+)?class\s+(\w+)', src[svc.end():])
        if cls:
            partial_services[cls.group(1)] = name

    for path, src in sources.items():
        svc = re.search(r'\[KRPCService\s*\(\s*Name\s*=\s*"([^"]+)"', src)
        name = svc.group(1) if svc else None
        if name is None:
            partial = re.search(r'public\s+static\s+partial\s+class\s+(\w+)', src)
            if partial:
                name = partial_services.get(partial.group(1))
        if name is None:
            continue
        members = services.setdefault(name, {})
        for m in member_re.finditer(src):
            kind, rtype, member, args = m.group(1), m.group(2).strip(), m.group(3), m.group(4)
            members[snake(member)] = (kind, " ".join(rtype.split()), args or "", path)
    return services


def check_types(services):
    """Flag any signature type kRPC would reject."""
    problems = []
    for service, members in sorted(services.items()):
        for py_name, (kind, rtype, args, path) in sorted(members.items()):
            where = "%s.%s (%s)" % (service, py_name, os.path.relpath(path, ROOT))

            for text, what in ((rtype, "return type"), (args, "parameter")):
                if not text:
                    continue
                for banned in BANNED:
                    if re.search(r"\b%s\b" % re.escape(banned), text):
                        problems.append("%s: %s uses banned type '%s' -> %s"
                                        % (where, what, banned, text))

            base = rtype.split("<")[0].strip()
            legal = (rtype in VALUE_TYPES
                     or rtype in MESSAGE_TYPES
                     or rtype.startswith(COLLECTIONS)
                     or base in VALUE_TYPES)
            if not legal:
                problems.append("%s: return type '%s' is not one kRPC accepts" % (where, rtype))

            if rtype.startswith(("IDictionary<", "Dictionary<")):
                key = rtype.split("<", 1)[1].split(",", 1)[0].strip()
                if key not in VALID_KEY_TYPES:
                    problems.append("%s: dictionary key type '%s' is illegal (kRPC allows %s)"
                                    % (where, key, ", ".join(sorted(VALID_KEY_TYPES))))
    return problems


def check_xml_docs():
    """The two client-side parsing traps, checked statically."""
    problems = []
    for path in sorted(glob.glob(os.path.join(ROOT, "src", "**", "*.cs"), recursive=True)):
        rel = os.path.relpath(path, ROOT)
        lines = io.open(path, encoding="utf-8").read().splitlines()

        block, start = [], 0
        for number, line in enumerate(lines + [""], 1):
            stripped = line.strip()
            if stripped.startswith("///"):
                if not block:
                    start = number
                block.append(stripped[3:])
                continue
            if not block:
                continue

            doc = "\n".join(block)
            block = []

            # Well-formedness. kRPC parses this XML during its scan; a malformed
            # comment throws there and disables the server.
            try:
                node = ET.fromstring("<doc>%s</doc>" % doc)
            except ET.ParseError as exc:
                problems.append("%s:%d: XML doc comment does not parse: %s" % (rel, start, exc))
                continue

            # The Python client does item[0] on every <item>, so a bare <item>text</item>
            # raises IndexError on the client, far from here.
            for item in node.iter("item"):
                if len(list(item)) == 0:
                    problems.append(
                        "%s:%d: <item> without a child element - the kRPC Python client "
                        "does item[0] and will raise IndexError. Use "
                        "<item><description>...</description></item>." % (rel, start))

            # Tags the client silently drops at top level. Content written in one of
            # these never reaches help().
            for tag in ("example", "exception", "value", "seealso", "typeparam"):
                if node.find(tag) is not None:
                    problems.append(
                        "%s:%d: <%s> at top level is silently dropped by the kRPC Python "
                        "client - fold it into <summary>." % (rel, start, tag))
    return problems


SERVICES_DIR = os.path.join(ROOT, "docs", "services")
API_INDEX = os.path.join(ROOT, "docs", "API.md")
MKDOCS = os.path.join(ROOT, "mkdocs.yml")

#: Pages of docs/services/ that are not a service: they carry no card and catalogue no member.
GUIDES = ("conventions.md",)

#: The card every service page carries, under "## At a glance": its first-column labels.
CARD = ("What it does", "Procedures", "Writes in game", "Layouts", "Born closed", "Refusals",
        "Python", "Tests")


def service_pages():
    return sorted(glob.glob(os.path.join(SERVICES_DIR, "*.md")))


def parse_api_doc():
    """Member names mentioned and catalogued in the service pages, per kRPC service.

    A page says which kRPC service(s) it documents on its "**kRPC service:**" line; every
    backticked `member` of the page counts as mentioned, and the members named in the first
    cell of a row of a table whose header starts with "| Member |" count as catalogued.
    Several pages may document one kRPC service (conn.control: AttitudeV1, Translation,
    PlacementV1...). Returns (mentioned, listed, problems)."""
    mentioned, listed, problems = {}, {}, []
    for path in service_pages():
        if os.path.basename(path) in GUIDES:
            continue
        rel = os.path.relpath(path, ROOT).replace("\\", "/")
        text = io.open(path, encoding="utf-8").read()
        line = re.search(r"^\*\*kRPC service:\*\*(.*)$", text, re.MULTILINE)
        services = re.findall(r"`conn\.(\w+)`", line.group(1)) if line else []
        if not services:
            problems.append("%s: no '**kRPC service:** `conn.<name>`' line" % rel)
            continue
        card = text.split("\n## At a glance", 1)
        if len(card) < 2:
            problems.append("%s: no '## At a glance' card" % rel)
        else:
            body = card[1].split("\n## ", 1)[0]
            for label in CARD:
                if not re.search(r"^\|\s*\*\*%s\*\*\s*\|" % re.escape(label), body, re.MULTILINE):
                    problems.append("%s: the card has no '%s' row" % (rel, label))

        seen, rows = set(), set()
        in_member_table = False
        fence = False
        for line in text.splitlines():
            if line.startswith("```"):
                fence = not fence
            # Anywhere in the page: `member`, `member(args)`.
            for token in re.findall(r"`([a-z_][a-z0-9_]*)\s*(?:\([^`]*\))?`", line):
                seen.add(token)

            # The reverse direction is checked only against tables that CATALOGUE
            # members, identified by a "Member" header. Prose is full of backticked
            # words that are not member names, and the pages also contain data tables -
            # the recovery-ledger categories, for instance - whose first column is
            # deliberately not a member name.
            if fence or not line.strip().startswith("|"):
                in_member_table = False
                continue
            if re.match(r"\|\s*Member\s*\|", line):
                in_member_table = True
                continue
            if not in_member_table:
                continue
            first = line.split("|")[1] if line.count("|") >= 2 else ""
            for cell in re.findall(r"`([a-z_][a-z0-9_]*)\s*(?:\([^`]*\))?`", first):
                rows.add(cell)
        for service in services:
            mentioned.setdefault(service, set()).update(seen)
            listed.setdefault(service, set()).update(rows)
    return mentioned, listed, problems


def slugify(text):
    """The anchor Python-Markdown's toc extension gives a heading (the mkdocs default)."""
    import unicodedata
    text = re.sub(r"\[([^\]]*)\]\([^)]*\)", r"\1", text).replace("`", "").replace("*", "")
    value = unicodedata.normalize("NFKD", text).encode("ascii", "ignore").decode("ascii")
    value = re.sub(r"[^\w\s-]", "", value).strip().lower()
    return re.sub(r"[-\s]+", "-", value)


def anchors_of(path):
    found, counts, fence = set(), {}, False
    for line in io.open(path, encoding="utf-8").read().splitlines():
        if line.startswith("```"):
            fence = not fence
            continue
        m = None if fence else re.match(r"^#{1,6} (.*)$", line)
        if m:
            slug = slugify(m.group(1))
            n = counts.get(slug, 0)
            counts[slug] = n + 1
            found.add(slug if n == 0 else "%s_%d" % (slug, n))
    return found


def check_reference_links():
    """The index links every service page, the mkdocs nav lists every one, and every relative
    link of the reference (the index and the pages) resolves, anchor included. mkdocs --strict
    fails on a missing file but only logs a missing anchor."""
    problems = []
    pages = service_pages()
    index = io.open(API_INDEX, encoding="utf-8").read()
    nav = io.open(MKDOCS, encoding="utf-8").read()
    for path in pages:
        name = "services/" + os.path.basename(path)
        if "](%s" % name not in index:
            problems.append("docs/API.md: does not link %s" % name)
        if name not in nav:
            problems.append("mkdocs.yml: the nav does not list %s" % name)
    anchors = {}
    for path in [API_INDEX] + pages:
        rel = os.path.relpath(path, ROOT).replace("\\", "/")
        fence = False
        for number, line in enumerate(io.open(path, encoding="utf-8").read().splitlines(), 1):
            if line.startswith("```"):
                fence = not fence
            if fence:
                continue
            for target in re.findall(r"\]\(([^)\s]+)\)", line):
                if re.match(r"^(https?:|mailto:)", target):
                    continue
                file_part, _, anchor = target.partition("#")
                dest = os.path.normpath(os.path.join(os.path.dirname(path), file_part)) if file_part else path
                if not os.path.exists(dest):
                    problems.append("%s:%d: link to %s, no such file" % (rel, number, target))
                    continue
                if anchor and dest.endswith(".md"):
                    if dest not in anchors:
                        anchors[dest] = anchors_of(dest)
                    if anchor not in anchors[dest]:
                        problems.append("%s:%d: link to %s, no such anchor" % (rel, number, target))
    return problems


def check_versions():
    """Every place that states a version must state the same one.

    Four files carry it independently, and nothing but this ties them together. When they
    drift, CKAN reads one and KSP-AVC reads another, and the two contradict each other on
    a public page - the kind of inconsistency that makes people distrust the rest.

    Also checks that each plugin's KSPAssemblyDependency matches the Core's own
    KSPAssembly major and minor. Get that wrong and KSP does not error: it silently skips
    the plugin, and the only trace is one line in a 200 MB log.
    """
    problems = []
    seen = {}

    changelog = os.path.join(ROOT, "CHANGELOG.md")
    version = None
    if os.path.exists(changelog):
        for line in io.open(changelog, encoding="utf-8"):
            match = re.match(r"^##\s*\[([0-9]+\.[0-9]+\.[0-9]+)\]\s*[-—]?\s*(\S+)?", line)
            if match:
                version = match.group(1)
                seen["CHANGELOG.md"] = version
                date = match.group(2) or ""
                if not re.match(r"^\d{4}-\d{2}-\d{2}$", date):
                    problems.append(
                        "CHANGELOG.md: the top entry has no yyyy-mm-dd date - set it to "
                        "the day you actually publish")
                break
    if version is None:
        problems.append("CHANGELOG.md: no '## [x.y.z]' heading found")
        return problems

    avc = os.path.join(ROOT, "distribution", "KRPC.Bridge.version")
    if os.path.exists(avc):
        data = json.load(io.open(avc, encoding="utf-8"))
        v = data.get("VERSION", {})
        seen["KRPC.Bridge.version"] = "%s.%s.%s" % (v.get("MAJOR"), v.get("MINOR"), v.get("PATCH"))

    for path in sorted(glob.glob(os.path.join(ROOT, "src", "**", "AssemblyInfo.cs"),
                                 recursive=True)):
        rel = os.path.relpath(path, ROOT)
        text = io.open(path, encoding="utf-8").read()
        for attribute in ("AssemblyVersion", "AssemblyFileVersion"):
            match = re.search(r'%s\s*\(\s*"([0-9]+\.[0-9]+\.[0-9]+)' % attribute, text)
            if match:
                seen["%s (%s)" % (rel, attribute)] = match.group(1)

    wrong = {where: found for where, found in seen.items() if found != version}
    if wrong:
        problems.append("version mismatch - CHANGELOG.md says %s but:" % version)
        for where, found in sorted(wrong.items()):
            problems.append("    %-56s says %s" % (where, found))

    # KSPAssembly / KSPAssemblyDependency, which are a separate numbering entirely.
    core = os.path.join(ROOT, "src", "Core", "AssemblyInfo.cs")
    declared = None
    if os.path.exists(core):
        match = re.search(r'KSPAssembly\s*\(\s*"KRPC\.Bridge\.Core"\s*,\s*(\d+)\s*,\s*(\d+)',
                          io.open(core, encoding="utf-8").read())
        if match:
            declared = (match.group(1), match.group(2))
    if declared:
        for path in sorted(glob.glob(os.path.join(ROOT, "src", "Plugins", "*", "AssemblyInfo.cs"))):
            rel = os.path.relpath(path, ROOT)
            for line in io.open(path, encoding="utf-8"):
                if line.lstrip().startswith("//"):
                    continue
                match = re.search(
                    r'KSPAssemblyDependency\s*\(\s*"KRPC\.Bridge\.Core"\s*,\s*(\d+)\s*,\s*(\d+)',
                    line)
                if match and (match.group(1), match.group(2)) != declared:
                    problems.append(
                        "%s: depends on Core %s.%s but Core declares %s.%s - KSP will "
                        "silently SKIP this plugin"
                        % (rel, match.group(1), match.group(2), declared[0], declared[1]))
    return problems


def check_provenance_refs():
    """Every `src/...:N` or `File.cs:N` in docs/ and README.md must name an existing
    file with at least N lines. A bare file name matching several files is ambiguous:
    it is skipped and counted, not guessed."""
    by_name = {}
    for path in glob.glob(os.path.join(ROOT, "src", "**", "*.cs"), recursive=True) + glob.glob(os.path.join(ROOT, "build", "replay", "*.cs")):
        by_name.setdefault(os.path.basename(path), []).append(path)
    pages = glob.glob(os.path.join(ROOT, "docs", "**", "*.md"), recursive=True)
    pages.append(os.path.join(ROOT, "README.md"))
    problems, checked, ambiguous = [], 0, 0
    for page in pages:
        if not os.path.exists(page):
            continue
        text = io.open(page, encoding="utf-8").read()
        for match in re.finditer(r"((?:src/[\w/.-]+/)?[\w.-]+\.cs):(\d+)", text):
            ref, line = match.group(1), int(match.group(2))
            if ref.startswith("src/"):
                candidates = [os.path.join(ROOT, ref)] if os.path.exists(os.path.join(ROOT, ref)) else []
            else:
                candidates = by_name.get(ref, [])
                if len(candidates) > 1:
                    ambiguous += 1
                    continue
            where = os.path.relpath(page, ROOT).replace(os.sep, "/")
            if not candidates:
                problems.append("%s: %s:%d - no such file" % (where, ref, line))
                continue
            checked += 1
            count = len(io.open(candidates[0], encoding="utf-8", errors="replace").read().splitlines())
            if line > count:
                problems.append("%s: %s:%d - file has only %d lines" % (where, ref, line, count))
    print("provenance references checked: %d (ambiguous bare names skipped: %d)" % (checked, ambiguous))
    return problems


def main():
    services = parse_sources()
    if not services:
        print("no kRPC services found in src/ - has the layout changed?")
        return 1

    mentioned, listed, problems = parse_api_doc()

    total = 0
    for service, members in sorted(services.items()):
        total += len(members)
        py_service = snake(service)

        # Template is example code, not a shipped service.
        if service == "Template":
            continue

        if py_service not in mentioned:
            problems.append("docs/services/: no page names `conn.%s` on its '**kRPC service:**' line"
                            % py_service)
            continue

        for name in sorted(set(members) - listed[py_service]):
            where = "mentioned but in no member table" if name in mentioned[py_service] else "not documented"
            problems.append("docs/services/: conn.%s.%s is %s" % (py_service, name, where))

        # The reverse - something the docs promise that no longer exists - is checked
        # only against table rows, where members are catalogued. Prose is full of
        # backticked words that are not member names.
        for name in sorted(listed[py_service] - set(members)):
            problems.append("docs/services/: conn.%s.%s is listed in a table but not declared "
                            "in C#" % (py_service, name))

    problems += check_reference_links()
    problems += check_types(services)
    problems += check_xml_docs()
    problems += check_versions()
    problems += check_provenance_refs()

    print("services: %s" % ", ".join("conn." + snake(s) for s in sorted(services)))
    print("kRPC members declared: %d" % total)
    print()

    if problems:
        print("%d problem(s):" % len(problems))
        for problem in problems:
            print("  " + problem)
        return 1

    print("OK - docs match the code, no illegal signature types, XML docs parse.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
