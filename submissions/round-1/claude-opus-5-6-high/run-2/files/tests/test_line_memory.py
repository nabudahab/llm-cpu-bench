"""Check SoCs whose fabric reaches the RAM through a line port of its own.

Covers the shared interface between the fabric and the RAM component, the
integration define, and tile arrays whose tiles contain their caches.
Run: PYTHONPATH=.:verification python3 -m unittest tests.test_line_memory
"""
import json
from pathlib import Path
import tempfile
import tomllib
import unittest

from scripts.build import manifests
from scripts.build.layout import Layout
from tests.soc_inputs import fixture_input, fixture_path, soc_text, supplied_configs

ROOT = Path(__file__).resolve().parents[1]


def line_socs():
    """Return the supplied SoCs whose fabric declares a line memory interface."""
    found = []
    for path in supplied_configs():
        if 'socs' in tomllib.loads(path.read_text()):
            continue
        declaration = tomllib.loads(soc_text(path))
        if 'fabric' not in declaration:
            continue
        fabric, _ = manifests.load_inherited(Path(declaration['fabric']), manifests.COMPONENT, ())
        if fabric.get('interfaces', {}).get('line_memory'):
            found.append(path)
    return found


class LineMemoryTests(unittest.TestCase):
    """Verify that a fabric and a RAM agree about the line port."""

    def setUp(self):
        directory = tempfile.TemporaryDirectory(prefix='prism-line-memory-')
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        self.socs = line_socs()
        self.assertTrue(self.socs, 'a supplied SoC must use a line memory interface')

    def configured(self, text, name):
        path = self.root / f'{name}.toml'
        path.write_text(text)
        layout = Layout(path, build_root=self.root / name)
        return layout, (layout.generated / 'tile_selection.vh').read_text()

    def replace_ram(self, text, component):
        ram = tomllib.loads(text)['components']['ram']
        self.assertEqual(text.count(json.dumps(ram)), 1)
        return text.replace(json.dumps(ram), json.dumps(str(component)))

    def test_define_follows_the_fabric(self):
        _, scalar = self.configured(soc_text(fixture_path('scalar')), 'scalar')
        self.assertNotIn('`define PRISM_LINE_MEMORY', scalar)
        for path in self.socs:
            with self.subTest(soc=path.name):
                _, package = self.configured(soc_text(path), path.stem)
                self.assertIn('`define PRISM_LINE_MEMORY', package)

    def test_ram_without_the_line_port_is_rejected(self):
        plain = fixture_input('scalar', 'components', 'ram')
        for path in self.socs:
            with self.subTest(soc=path.name):
                text = self.replace_ram(soc_text(path), plain)
                with self.assertRaisesRegex(ValueError, 'interfaces.line_memory'):
                    self.configured(text, path.stem)

    def test_line_ram_is_rejected_by_other_fabrics(self):
        line_ram = tomllib.loads(soc_text(self.socs[0]))['components']['ram']
        text = self.replace_ram(soc_text(fixture_path('scalar')), line_ram)
        with self.assertRaisesRegex(ValueError, 'interfaces.line_memory'):
            self.configured(text, 'scalar')

    def test_tiles_with_their_own_caches_form_an_array(self):
        for path in self.socs:
            with self.subTest(soc=path.name):
                layout, _ = self.configured(soc_text(path), path.stem)
                self.assertEqual([tile['hart_id'] for tile in layout.tile_records],
                                 list(range(len(layout.tile_records))))
                for tile in layout.tile_records:
                    self.assertIsNone(tile['data_cache'])
                    self.assertIsNone(tile['coherence_protocol'])


if __name__ == '__main__':
    unittest.main()
