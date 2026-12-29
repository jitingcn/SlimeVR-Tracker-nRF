"""Behavioral lexical fixtures; deliberately independent of production source."""
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent / "python"))
from c_extract import (
    SourceBundle, connection_sources, console_sources, esb_sources, extract_block,
    extract_declaration_from_files, extract_define_from_files, extract_from_files,
    extract_match, extract_match_from_files, extract_span, extract_typedef_from_files,
    sensor_function, sensor_sources, system_sources, tcal_sources,
)
from connection_extract import composite_limit, suppression


FUNCTION = r"^static int selected\(void\)\s*\{"


class ExtractBlockTests(unittest.TestCase):
    def test_preserves_nested_body_and_lexical_braces(self):
        body = r'''static int selected(void)
{
    char close = '}';
    char open = '{';
    char quote = '\'';
    char slash = '\\';
    const char *text = "escaped \" } /* and {";
    /* } { */
    // } {
    if (open) { return close; }
    return 0;
}'''
        self.assertEqual(extract_block("int before;\n" + body + "\nint after;", FUNCTION), body)

    def test_ignores_fake_definitions_in_comments_and_literals(self):
        body = "static int selected(void) { return 1; }"
        source = '/*\nstatic int selected(void) { }\n*/\n'
        source += 'const char *s = "static int selected(void) { }";\n'
        self.assertEqual(extract_block(source + body, FUNCTION), body)

    def test_escaped_newline_in_literal_and_line_comment(self):
        body = 'static int selected(void) {\nchar *s = "a\\\n}b";\n// } \\\n{ ignored\nreturn 0;\n}'
        self.assertEqual(extract_block(body, FUNCTION), body)

    def test_crlf_and_escaped_crlf(self):
        body = 'static int selected(void) {\r\n// } \\\r\n{ ignored\r\nreturn 0;\r\n}'
        self.assertEqual(extract_block(body, FUNCTION), body)

    def test_semicolon_preserves_intervening_trivia(self):
        body = 'struct item { int value; } /* comment } */\n ;'
        self.assertEqual(extract_block(body + '\nint other;', r'^struct item \{', True), body)
        self.assertEqual(extract_block(body, r'^struct item \{'), 'struct item { int value; }')

    def test_signature_variants_are_caller_selected(self):
        body = 'static inline unsigned selected(\n int value\n)\n{ return value; }'
        pattern = r'^static inline unsigned selected\([^;{]*\)\s*\{'
        self.assertEqual(extract_block(body, pattern), body)
        with self.assertRaises(ValueError):
            extract_block(body, FUNCTION)

    def test_explicit_signature_excludes_call_conditions(self):
        body = 'static int selected(void) { return 1; }'
        source = body + '\nvoid caller(void) {\n    if (selected()) {}\n    while (selected()) {}\n}'
        self.assertEqual(extract_block(source, FUNCTION), body)
        # A broad return-type selector is not silently resolved to its first hit.
        with self.assertRaises(ValueError):
            extract_block(source, r'^(?:static )?[^;\n]+\bselected\([^;{]*\)\s*\{')

    def test_missing_ambiguous_and_prototype(self):
        for source in ('', 'static int selected(void);',
                       'static int selected(void) {}\nstatic int selected(void) {}',
                       '#if A\nstatic int selected(void) {}\n#else\nstatic int selected(void) {}\n#endif'):
            with self.subTest(source=source), self.assertRaises(ValueError):
                extract_block(source, FUNCTION)

    def test_unclosed_lexical_constructs(self):
        for suffix in ('/* missing', '"missing', "'missing", '"escape\\', "'escape\\", '"raw\nnewline"'):
            with self.subTest(suffix=suffix), self.assertRaises(ValueError):
                extract_block('static int selected(void) { ' + suffix + ' }', FUNCTION)

    def test_unclosed_nested_block(self):
        with self.assertRaises(ValueError):
            extract_block('static int selected(void) { if (1) { }', FUNCTION)

    def test_required_semicolon_is_not_arbitrary_next_byte(self):
        for suffix in ('', ' x', ' /* missing'):
            with self.subTest(suffix=suffix), self.assertRaises(ValueError):
                extract_block('struct item { int x; }' + suffix, r'^struct item \{', True)

    def test_selector_requires_opening_brace(self):
        for pattern in (r'^static int selected', r'^static int selected.*\{.*\{'):
            with self.subTest(pattern=pattern), self.assertRaises(ValueError):
                extract_block('static int selected(void) { if (1) { } }', pattern)


class ExtractFilesTests(unittest.TestCase):
    def test_definition_in_sibling_with_prototype_and_masked_decoys(self):
        body = 'static int selected(void) /* { */\n{ if (1) { return \'}\'; } return 0; }'
        with TemporaryDirectory() as directory:
            header = Path(directory) / 'api.h'
            source = Path(directory) / 'module.c'
            header.write_text('static int selected(void);\n/*\nstatic int selected(void) {}\n*/\n'
                              'const char *text = "static int selected(void) {}";\n')
            source.write_text('int before;\n' + body + '\nint after;')
            self.assertEqual(extract_from_files(iter([header, source]), FUNCTION), body)
            bundle = SourceBundle([header, source])
            self.assertEqual(extract_from_files(bundle, FUNCTION), body)
            self.assertEqual(extract_match_from_files(bundle, r'selected\(void\)\s*\{'),
                             'selected(void) /* { */\n{')

    def test_absent_and_prototype_only(self):
        for text in ('', 'static int selected(void);'):
            with self.subTest(text=text), self.assertRaises(ValueError):
                sources = SourceBundle.from_texts({
                    Path('api.h'): text, Path('module.c'): 'static int other(void) { return 1; }',
                })
                extract_from_files(sources, FUNCTION)

    def test_duplicate_locations_within_and_across_files(self):
        cases = (
            (extract_from_files, FUNCTION, 'static int selected(void) { return 1; }'),
            (extract_match_from_files, r'^int selected;', 'int selected;'),
            (extract_declaration_from_files, 'selected', 'static int selected = 1;'),
            (extract_define_from_files, 'selected', '#define selected 1'),
            (extract_typedef_from_files, 'selected', 'typedef void (*selected)(int);'),
        )
        for extract, selector, definition in cases:
            for second in ('a.c', 'b.c'):
                with self.subTest(extract=extract.__name__, second=second):
                    texts = {Path('a.c'): '\n' + definition, Path('b.c'): 'int other;'}
                    texts[Path(second)] += '\n\n' + definition
                    with self.assertRaises(ValueError) as error:
                        extract(SourceBundle.from_texts(texts), selector)
                    self.assertIn('a.c:2', str(error.exception))
                    line = 4 if second == 'a.c' else 3
                    self.assertIn(f'{second}:{line}', str(error.exception))

    def test_malformed_sibling_invalidates_unique_match(self):
        for suffix in ('/* unfinished', '"unfinished', "'unfinished"):
            with self.subTest(suffix=suffix):
                with self.assertRaises(ValueError) as error:
                    sources = SourceBundle.from_texts({
                        Path('a.c'): 'static int selected(void) { return 0; }',
                        Path('b.c'): 'int before;\n' + suffix,
                    })
                    extract_from_files(sources, FUNCTION)
                self.assertIn('b.c', str(error.exception))

    def test_historical_feature_probe_only_allows_absence(self):
        definition = "static int selected(void) {}"
        sources = SourceBundle.from_texts({"a.c": definition, "b.c": "/* hidden */"})
        self.assertTrue(sources.has(FUNCTION))
        self.assertFalse(sources.has("hidden"))
        for sibling in (definition, "/* unfinished"):
            with self.subTest(sibling=sibling), self.assertRaises(ValueError):
                SourceBundle.from_texts({"a.c": definition, "b.c": sibling}).has(FUNCTION)

    def test_inner_fragment_uses_masked_offsets(self):
        text = '/* case A: */ switch (key) { case A: log("case A:"); break; }'
        self.assertEqual(extract_match(text, r"case A:.*?;"), 'case A: log("case A:");')
        with self.assertRaises(ValueError):
            extract_match(text + "\ncase A: break;", r"case A:")

    def test_inner_span_checks_both_boundaries_independently(self):
        body = 'if (ready) { begin(); log("end();"); /* begin(); */ end(); }'
        first, last = r'begin\(\);', r'end\(\);'
        expected = 'begin(); log("end();"); /* begin(); */ '
        self.assertEqual(extract_span(body, first, last), expected)
        self.assertEqual(extract_span(body, first, last, include_last=True), expected + 'end();')
        for text in ('begin();', 'end(); begin();', 'begin();' + body, body + 'end();'):
            with self.subTest(text=text), self.assertRaises(ValueError):
                extract_span(text, first, last)

    def test_block_and_semicolon_must_end_in_same_file(self):
        item = 'struct item { int x; } /* ; */'
        for text, sibling, pattern, semicolon in (
            ('static int selected(void) { if (1) {}', '}', FUNCTION, False),
            (item, ';', r'^struct item \{', True),
            (item + '\nint other;', '', r'^struct item \{', True),
        ):
            with self.subTest(text=text), self.assertRaises(ValueError):
                sources = SourceBundle.from_texts({Path('a.c'): text, Path('b.c'): sibling})
                extract_from_files(sources, pattern, semicolon=semicolon)
        sources = SourceBundle.from_texts({Path('a.c'): item + '\n;'})
        self.assertEqual(extract_from_files(sources, r'^struct item \{', True), item + '\n;')

    def test_named_definitions_preserve_nested_syntax_and_ignore_decoys(self):
        callback = 'typedef int (*handler)(int, void (*done)(int));'
        entry = 'typedef struct {\n    struct { int x; } point;\n    handler run; /* }; */\n} entry;'
        table = ('static const struct { const char *name; entry value; } commands[] = {\n'
                 '    { "};", { { 1 }, NULL } }, /* }; */\n};')
        define = '#define WRAP(x) \\\n    ((x) + sizeof("/*"))'
        sources = SourceBundle.from_texts({
            Path('api.h'): ('/*\ntypedef int handler;\n#define WRAP 0\n*/\n'
                            'const char *text = "typedef int entry; static int commands;";\n'
                            '#define WRAP_EXTRA 2\n' + callback + '\n' + entry),
            Path('commands.c'): ('void run(void) {\nstatic int commands;\n}\n'
                                 'static int commands_count;\n' + define + '\n' + table + '\nint after;'),
        })
        self.assertEqual(extract_typedef_from_files(sources, 'handler'), callback)
        self.assertEqual(extract_typedef_from_files(sources, 'entry'), entry)
        self.assertEqual(extract_declaration_from_files(sources, 'commands'), table)
        self.assertEqual(extract_define_from_files(sources, 'WRAP'), define)

    def test_declaration_names_and_registration_arguments(self):
        definitions = {
            'first': 'static int first, second;',
            'lock': 'K_MUTEX_DEFINE(lock);',
            'init': 'SYS_INIT(init, POST_KERNEL, 10);',
            'command': 'STRUCT_SECTION_ITERABLE(command_type, command) = { .run = init };',
        }
        sources = SourceBundle.from_texts({
            Path('module.c'): 'static int init(void);\n' + '\n'.join(definitions.values()),
        })
        for name, expected in definitions.items():
            with self.subTest(name=name):
                self.assertEqual(extract_declaration_from_files(sources, name), expected)

    def test_named_lookups_reject_non_definitions(self):
        sources = SourceBundle.from_texts({
            Path('api.h'): 'static int selected(void);\n#define selected_extra 1\n',
            Path('module.c'): 'typedef struct { int selected; } other;\n// #define selected 2',
        })
        for extract in (extract_declaration_from_files, extract_define_from_files,
                        extract_typedef_from_files):
            with self.subTest(extract=extract.__name__), self.assertRaises(ValueError):
                extract(sources, 'selected')


SPLIT_MANIFESTS = (
    (connection_sources, 'src/connection', ('connection.c', 'connection_raw.c', 'connection_internal.h')),
    (tcal_sources, 'src/sensor/calibration', ('tcal_runtime.c', 'tcal_backup.c')),
    (system_sources, 'src/system', ('system.c', 'button.c')),
)


class SourceManifestTests(unittest.TestCase):
    def test_required_primary_and_ordered_optional_siblings(self):
        manifests = (
            (esb_sources, 'src/connection', ('esb.c', 'esb_clocks.c', 'esb_remote.c', 'esb_internal.h')),
            (console_sources, 'src', ('console.c', 'console_commands.c', 'console_internal.h')),
            (sensor_sources, 'src/sensor', ('sensor.c', 'sensor_scan.c', 'sensor_temp.c', 'sensor_internal.h')),
            *SPLIT_MANIFESTS,
        )
        for manifest, subdir, names in manifests:
            with self.subTest(manifest=manifest.__name__), TemporaryDirectory() as directory:
                root = Path(directory)
                folder = root / subdir
                folder.mkdir(parents=True)
                paths = tuple(folder / name for name in names)
                (folder / (paths[0].stem + '_unrelated.c')).touch()
                paths[0].touch()
                self.assertEqual(tuple(manifest(root)), paths[:1])
                for sibling in reversed(paths[1:]):
                    sibling.touch()
                self.assertEqual(tuple(manifest(root)), paths)
                paths[0].unlink()
                with self.assertRaises(FileNotFoundError):
                    tuple(manifest(root))

    def test_esb_primary_override_replaces_default_in_snapshot_directory(self):
        with TemporaryDirectory() as directory:
            folder = Path(directory)
            primary = folder / 'snapshot.c'
            sibling = folder / 'esb_remote.c'
            for path in (primary, sibling, folder / 'esb.c'):
                path.touch()
            self.assertEqual(tuple(esb_sources(primary=primary)), (primary, sibling))

    def test_sensor_override_uses_only_the_snapshot_and_its_siblings(self):
        with TemporaryDirectory() as directory:
            folder = Path(directory)
            primary = folder / 'snapshot.c'
            body = 'static int sensor_scan(void) { return 1; }'
            primary.write_text(body)
            (folder / 'sensor.c').write_text('int sensor_scan(void) { return 0; }')
            self.assertEqual(sensor_function(sensor_sources(primary=primary), 'sensor_scan'), body)

            primary.write_text('static int sensor_scan(void);\n')
            (folder / 'sensor_scan.c').write_text(body)
            (folder / 'sensor_internal.h').write_text('uint32_t read_epoch(void);')
            epoch = 'static inline uint32_t read_epoch(\n    void) { return 42; }'
            (folder / 'sensor_temp.c').write_text(epoch)
            sources = sensor_sources(primary=str(primary))
            self.assertEqual(sensor_function(sources, 'sensor_scan'), body)
            self.assertEqual(sensor_function(sources, 'read_epoch'), epoch)

            primary.write_text(body)
            with self.assertRaisesRegex(ValueError, 'found 2'):
                sensor_function(sensor_sources(primary=primary), 'sensor_scan')


class SplitManifestTests(unittest.TestCase):
    body = 'static int selected(void) { return value; }'
    decoys = ('static int selected(void);\n/*\nstatic int selected(void) {}\n*/\n'
              'const char *text = "escaped\\\nstatic int selected(void) {}";\n')

    def module(self, subdir, names):
        temporary = TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        root = Path(temporary.name)
        folder = root / subdir
        folder.mkdir(parents=True)
        return root, folder / names[0], folder / names[1]

    def test_single_file(self):
        for manifest, subdir, names in SPLIT_MANIFESTS:
            with self.subTest(manifest=manifest.__name__):
                root, primary, _ = self.module(subdir, names)
                primary.write_text(self.decoys + 'static int value;\n' + self.body)
                sources = manifest(root)
                self.assertEqual(extract_from_files(sources, FUNCTION), self.body)
                self.assertEqual(extract_declaration_from_files(sources, 'value'), 'static int value;')

    def test_split_definitions(self):
        for manifest, subdir, names in SPLIT_MANIFESTS:
            with self.subTest(manifest=manifest.__name__):
                root, primary, sibling = self.module(subdir, names)
                primary.write_text(self.decoys + 'typedef enum { READY } state_t;\nint value;')
                sibling.write_text('#define LIMIT 3\nextern int value;\n' + self.body)
                if manifest is connection_sources:
                    primary.with_name('connection_internal.h').write_text(
                        'extern int value;\nint selected(void);\n')
                sources = manifest(root)
                self.assertEqual(extract_from_files(sources, FUNCTION), self.body)
                self.assertEqual(extract_define_from_files(sources, 'LIMIT'), '#define LIMIT 3')
                self.assertEqual(extract_typedef_from_files(sources, 'state_t'), 'typedef enum { READY } state_t;')
                self.assertEqual(extract_declaration_from_files(sources, 'value'), 'int value;')

    def test_duplicate_definition(self):
        for manifest, subdir, names in SPLIT_MANIFESTS:
            with self.subTest(manifest=manifest.__name__):
                root, primary, sibling = self.module(subdir, names)
                primary.write_text(self.body)
                sibling.write_text(self.body)
                with self.assertRaisesRegex(ValueError, 'found 2') as error:
                    extract_from_files(manifest(root), FUNCTION)
                self.assertIn(f'{primary}:1', str(error.exception))
                self.assertIn(f'{sibling}:1', str(error.exception))

    def test_missing_definition(self):
        for manifest, subdir, names in SPLIT_MANIFESTS:
            with self.subTest(manifest=manifest.__name__):
                root, primary, sibling = self.module(subdir, names)
                primary.write_text(self.decoys)
                sibling.write_text('static int selected(void);')
                with self.assertRaisesRegex(ValueError, 'found 0'):
                    extract_from_files(manifest(root), FUNCTION)

    def test_malformed_sibling(self):
        for manifest, subdir, names in SPLIT_MANIFESTS:
            root, primary, sibling = self.module(subdir, names)
            primary.write_text(self.body)
            for malformed in ('/* unfinished', '"unfinished', 'void other(void) {', '}'):
                with self.subTest(manifest=manifest.__name__, malformed=malformed):
                    sibling.write_text(malformed)
                    with self.assertRaises(ValueError) as error:
                        extract_from_files(manifest(root), FUNCTION)
                    self.assertIn(str(sibling), str(error.exception))

    def test_primary_override_isolates_snapshot(self):
        for manifest, subdir, names in SPLIT_MANIFESTS:
            with self.subTest(manifest=manifest.__name__):
                root, primary, sibling = self.module(subdir, names)
                primary.write_text(self.decoys)
                sibling.write_text('static int selected(void) { return 99; }')
                snapshot = root / 'snapshot.c'
                snapshot.write_text(self.decoys)
                snapshot.with_name(names[0]).write_text(self.body)
                with self.assertRaisesRegex(ValueError, 'found 0'):
                    extract_from_files(manifest(root, primary=snapshot), FUNCTION)
                snapshot.with_name(names[1]).write_text(self.body)
                self.assertEqual(extract_from_files(manifest(root, primary=str(snapshot)), FUNCTION), self.body)


class ConnectionFragmentTests(unittest.TestCase):
    def test_suppression_excludes_unrelated_neighbors_after_raw_split(self):
        state = 'static struct k_spinlock ota_suppress_lock;'
        setter = 'void connection_set_ota_suppressed(bool value) { ota_suppressed = value; }'
        sources = SourceBundle.from_texts({
            'connection.c': '\n'.join((state, 'void unrelated(void) {}', setter,
                                       'static bool ota_suppressed;', '#define OTA_SUPPRESS_TIMEOUT_MS 100')),
            'connection_raw.c': 'static int64_t ota_suppress_start_time;\n'
                                'bool connection_get_ota_suppressed(void) { return ota_suppressed; }\n'
                                'static bool connection_ota_suppression_active(int64_t now) { return false; }',
        })
        fragment = suppression(sources)
        self.assertIn(state, fragment)
        self.assertIn(setter, fragment)
        self.assertIn('static int64_t ota_suppress_start_time;', fragment)
        self.assertNotIn('unrelated', fragment)

    def test_composite_limit_requires_one_complete_guarded_pair(self):
        macro = '#define COMPOSITE_MAX_SUB_DATA 64'
        pair = ('#if defined(CONFIG_CONNECTION_RELAY)\n/* narrow */\n'
                '#define COMPOSITE_MAX_SUB_DATA 60\n#else\n' + macro + '\n#endif')
        self.assertEqual(composite_limit(SourceBundle.from_texts({'connection.c': pair})), pair)
        for first, second in ((macro, ''), (pair, macro), (pair, pair)):
            with self.subTest(first=first, second=second), self.assertRaises(ValueError):
                composite_limit(SourceBundle.from_texts({'connection.c': first, 'connection_raw.c': second}))


if __name__ == '__main__':
    unittest.main()
