"""Small lexical C block extractor for host fixtures, not a C parser.

Callers own the definition/struct selector regex (including its opening brace).
No preprocessing is performed: duplicate conditional definitions are ambiguous.
Returned text is always an unchanged slice of the supplied source.
"""
from collections import defaultdict
from functools import cached_property
from pathlib import Path
import re


ESB_FILES = ("esb.c", "esb_clocks.c", "esb_remote.c", "esb_internal.h")
CONNECTION_FILES = ("connection.c", "connection_raw.c", "connection_internal.h")
CONSOLE_FILES = ("console.c", "console_commands.c", "console_internal.h")
SENSOR_FILES = ("sensor.c", "sensor_scan.c", "sensor_temp.c", "sensor_internal.h")
TCAL_FILES = ("tcal_runtime.c", "tcal_backup.c")
SYSTEM_FILES = ("system.c", "button.c")


def _code_mask(source):
    """Hide comments/literals while preserving offsets and physical newlines."""
    masked = list(source)
    i = 0
    size = len(source)
    while i < size:
        start = i
        if source.startswith("/*", i):
            end = source.find("*/", i + 2)
            if end < 0:
                raise ValueError(f"Unterminated C comment at offset {start}")
            i = end + 2
        elif source.startswith("//", i):
            i += 2
            while i < size:
                if source.startswith("\\\r\n", i):
                    i += 3
                elif source.startswith("\\\n", i):
                    i += 2
                elif source[i] in "\r\n":
                    break
                else:
                    i += 1
        elif source[i] in "\"'":
            quote = source[i]
            i += 1
            while i < size:
                if source[i] == quote:
                    i += 1
                    break
                if source[i] in "\r\n":
                    raise ValueError(f"Unterminated C literal at offset {start}")
                if source[i] == "\\":
                    if source.startswith("\\\r\n", i):
                        i += 3
                    else:
                        i += 2
                else:
                    i += 1
            else:
                raise ValueError(f"Unterminated C literal at offset {start}")
        else:
            i += 1
            continue
        for offset in range(start, i):
            if source[offset] not in "\r\n":
                masked[offset] = " "
    return "".join(masked)


def _single_match(code, pattern):
    matches = list(re.finditer(pattern, code, re.MULTILINE))
    if len(matches) != 1:
        raise ValueError(f"Expected one C construct, found {len(matches)}: {pattern}")
    return matches[0].span()


def extract_match(source, pattern):
    """Select an exact fragment inside an already extracted function or branch."""
    start, end = _single_match(_code_mask(source), pattern)
    return source[start:end]


def extract_span(body, first, last, *, include_last=False):
    """Require two unique, ordered boundaries within one extracted function."""
    code = _code_mask(body)
    start, first_end = _single_match(code, first)
    last_start, end = _single_match(code, last)
    if first_end > last_start:
        raise ValueError(f"Expected {first} before {last}")
    return body[start:end if include_last else last_start]


def extract_block(source, pattern, semicolon=False):
    """Extract one regex-selected balanced block, failing closed on mismatch.

    The selector must end at the construct's opening ``{``. ``semicolon``
    requires and includes a following semicolon, allowing intervening trivia.
    Signatures and return types deliberately remain a caller responsibility.
    """
    code = _code_mask(source)
    start, end = _single_match(code, pattern)
    return source[start:_block_end(code, start, end, pattern, semicolon)]


def _block_end(code, start, end, pattern, semicolon):
    opening = end - 1
    if opening < start or code[opening] != "{" or code.find("{", start, opening) != -1:
        raise ValueError(f"Selector must end at the first opening brace: {pattern}")
    depth = 0
    for end in range(opening, len(code)):
        if code[end] == "{":
            depth += 1
        elif code[end] == "}":
            depth -= 1
            if depth == 0:
                end += 1
                if semicolon:
                    while end < len(code) and code[end].isspace():
                        end += 1
                    if end == len(code) or code[end] != ";":
                        raise ValueError(f"Missing C construct semicolon: {pattern}")
                    end += 1
                return end
    raise ValueError(f"Unclosed C construct: {pattern}")


class _Source:
    def __init__(self, path):
        self.path = Path(path)

    @cached_property
    def text(self):
        with self.path.open(encoding="utf-8", newline="") as stream:
            return stream.read()

    def location(self, start):
        line = self.text.count("\n", 0, start) + 1
        return f"{self.path}:{line}"

    @cached_property
    def code(self):
        try:
            return _code_mask(self.text)
        except ValueError as error:
            offset = re.search(r"at offset (\d+)$", str(error))
            where = self.location(int(offset[1])) if offset else self.path
            raise ValueError(f"{where}: {error}") from error

    @cached_property
    def declarations(self):
        index = defaultdict(list)
        for start, end, head in _declarations(self):
            if re.match(r"extern\b|(?:struct|union|enum)\s+\w+\s*$", head):
                continue
            match = (
                re.match(r"(?:static\s+)?(?:(?:K_\w+_DEFINE|SYS_INIT)\s*\(|"
                         r"STRUCT_SECTION_ITERABLE\s*\(\s*\w+\s*,)\s*(\w+)\b", head)
                or re.match(r"[\w\s*]+\(\s*\*\s*(\w+)\s*\)\s*\(", head)
                or re.match(r"(?:\w+\b\s*|__\w+\([^)]*\)\s*|[*{}]\s*)+?"
                            r"(\w+)\s*(?=[,=\[]|$)", head)
            )
            if match:
                kind = "typedef" if re.match(r"typedef\b", head) else "declaration"
                index[kind, match[1]].append((start, end))
        return index


class SourceBundle:
    """An ordered snapshot. Read and mask each translation unit only on first use."""

    def __init__(self, paths):
        self._files = tuple(_Source(path) for path in paths)

    @classmethod
    def from_texts(cls, texts):
        """Load a path-to-text mapping, e.g. files from one Git revision."""
        bundle = cls(texts)
        for source, text in zip(bundle._files, texts.values()):
            source.text = text
        return bundle

    def __iter__(self):
        return (source.path for source in self._files)

    def has(self, pattern):
        """Allow a missing historical feature, but never an ambiguous one."""
        return _lookup(self, pattern, optional=True) is not None


def _manifest(primary, names):
    if not primary.is_file():
        raise FileNotFoundError(primary)
    optional = (primary.with_name(name) for name in names[1:])
    return SourceBundle([primary, *(path for path in optional if path.is_file())])


def esb_sources(root=None, *, primary=None):
    path = Path(primary) if primary is not None else Path(root) / "src/connection" / ESB_FILES[0]
    return _manifest(path, ESB_FILES)


def console_sources(root):
    return _manifest(Path(root) / "src" / CONSOLE_FILES[0], CONSOLE_FILES)


def sensor_sources(root=None, *, primary=None):
    path = Path(primary) if primary is not None else Path(root) / "src/sensor" / SENSOR_FILES[0]
    return _manifest(path, SENSOR_FILES)


def _indexed_manifest(root, primary, directory, names):
    path = Path(primary) if primary is not None else Path(root) / directory / names[0]
    sources = _manifest(path, names)
    # Check brace balance even in siblings that contribute no selected declarations.
    for source in sources._files:
        _ = source.declarations
    return sources


def connection_sources(root=None, *, primary=None):
    return _indexed_manifest(root, primary, "src/connection", CONNECTION_FILES)


def tcal_sources(root=None, *, primary=None):
    return _indexed_manifest(root, primary, "src/sensor/calibration", TCAL_FILES)


def system_sources(root=None, *, primary=None):
    return _indexed_manifest(root, primary, "src/system", SYSTEM_FILES)


def sensor_function(sources, name):
    return extract_from_files(
        sources,
        r"^(?:static\s+)?(?:(?:inline|ALWAYS_INLINE)\s+)?"
        r"(?:void|bool|int|float|int64_t|uint8_t|uint16_t|uint32_t|struct\s+\w+)"
        rf"\s+{re.escape(name)}\s*\([^;{{}}]*\)\s*\{{",
    )


def _lookup(sources, pattern, *, kind=None, optional=False):
    if not isinstance(sources, SourceBundle):
        sources = SourceBundle(sources)
    matches = []
    for source in sources._files:
        if kind:
            spans = source.declarations.get((kind, pattern), ())
        else:
            spans = (m.span() for m in re.finditer(pattern, source.code, re.MULTILINE))
        matches.extend((source, start, end) for start, end in spans)
    if not matches and optional:
        return None
    if len(matches) != 1:
        where = ", ".join(source.location(start) for source, start, _ in matches)
        if not where:
            where = ", ".join(map(str, sources))
        raise ValueError(f"Expected one C {kind or 'construct'}, found {len(matches)} "
                         f"in {where}: {pattern}")
    return matches[0]


def extract_from_files(sources, pattern, semicolon=False):
    """Require one definition across the manifest and balance it in its own file."""
    source, start, end = _lookup(sources, pattern)
    try:
        end = _block_end(source.code, start, end, pattern, semicolon)
    except ValueError as error:
        raise ValueError(f"{source.location(start)}: {error}") from error
    return source.text[start:end]


def extract_match_from_files(sources, pattern):
    source, start, end = _lookup(sources, pattern)
    return source.text[start:end]


def extract_define_from_files(sources, name):
    pattern = rf"^[ \t]*#[ \t]*define[ \t]+{re.escape(name)}\b"
    source, start, end = _lookup(sources, pattern)
    while True:
        newline = source.text.find("\n", end)
        if newline == -1:
            return source.text[start:]
        end = newline - 1 if source.text[newline - 1] == "\r" else newline
        if source.text[end - 1] != "\\":
            return source.text[start:end]
        end = newline + 1


def _declarations(source):
    """Yield file-scope statements with nested bodies elided from their names."""
    code = source.code
    start = cursor = depth = 0
    head = ""
    for token in re.finditer(r"^[ \t]*#(?:.*\\\r?\n)*.*|[{};]", code, re.MULTILINE):
        if token[0] == "{":
            if not depth:
                head += code[cursor:token.start()]
            depth += 1
        elif token[0] == "}":
            if not depth:
                raise ValueError(f"{source.location(token.start())}: unmatched closing brace")
            depth -= 1
            if not depth:
                cursor = token.end()
                if head.rstrip().endswith(")") and "=" not in head:
                    start, head = cursor, ""  # Function body, not a declaration.
                else:
                    head += "{}"
        elif not depth:
            if token[0] == ";":
                head += code[cursor:token.start()]
                stripped = head.lstrip()
                yield start + len(head) - len(stripped), token.end(), stripped
            start = cursor = token.end()
            head = ""
    if depth:
        raise ValueError(f"{source.location(start)}: unclosed brace")


def extract_declaration_from_files(sources, name):
    """Select a file-scope object by its first declarator or Zephyr registration."""
    source, start, end = _lookup(sources, name, kind="declaration")
    return source.text[start:end]


def extract_typedef_from_files(sources, name):
    source, start, end = _lookup(sources, name, kind="typedef")
    return source.text[start:end]
