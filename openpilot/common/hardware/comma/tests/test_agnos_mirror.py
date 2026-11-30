"""The comma's OS images come from the home Unraid box first, upstream's servers only as fallbacks (2026-11-30)."""
import importlib.util
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[5]
MANIFEST = Path(__file__).resolve().parents[1] / 'agnos.json'


def load_script():
  spec = importlib.util.spec_from_file_location('agnos_mirror', ROOT / 'scripts' / 'agnos_mirror.py')
  module = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(module)
  return module


def test_every_image_is_tried_on_unraid_first_with_upstream_behind_it():
  mirror = load_script().MIRROR
  for partition in json.loads(MANIFEST.read_text()):
    # agnos.py tries [url, *fallback_urls] in this order
    assert partition['url'].startswith(mirror + '/'), partition['name']
    fallbacks = partition['fallback_urls']
    assert fallbacks and all(u.startswith('https://') and not u.startswith(mirror) for u in fallbacks), partition['name']
    # same file name on every server: the hash in the manifest is what makes any of them safe
    assert {u.rsplit('/', 1)[-1] for u in (partition['url'], *fallbacks)} == {partition['url'].rsplit('/', 1)[-1]}


def test_upstream_entry_becomes_unraid_first_and_running_it_twice_changes_nothing():
  script = load_script()
  upstream = {'name': 'system', 'url': 'https://a.example/x/system-1.img.xz',
              'fallback_urls': ['https://b.example/y/system-1.img.xz'], 'hash': 'h'}
  once = script.mirrored(upstream)
  assert once['url'] == script.MIRROR + '/system-1.img.xz'
  assert once['fallback_urls'] == ['https://a.example/x/system-1.img.xz', 'https://b.example/y/system-1.img.xz']
  assert script.mirrored(once) == once
  assert script.mirrored({'name': 'xbl', 'url': 'https://a.example/xbl-2.img.xz'})['fallback_urls'] == ['https://a.example/xbl-2.img.xz']
