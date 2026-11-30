#!/usr/bin/env python3
"""Make the comma download its OS (AGNOS) images from the home Unraid box first, upstream's servers second.

  scripts/agnos_mirror.py            # copy missing images to Unraid, verify them, put Unraid first in agnos.json
  scripts/agnos_mirror.py --check    # only report: is every image on Unraid and first in agnos.json (exit 1 if not)

Why: on 2026-11-30 StarPilot's file server gave the comma 5 Mbit/s on a 160 Mbit/s link. The comma checks every
image against the hash in agnos.json, so any host that serves the same bytes is safe. The running (old) code on the
comma flashes with the NEW tree's agnos.json, so the links have to live in that file, not in code.

Run it after every upstream merge that changes agnos.json (take upstream's file in the conflict, then run this).
The Unraid address is its Tailscale one: it works at home and away while the comma's Tailscale is up; when it is
not, the download falls back to upstream's servers after one connect timeout (60 s) per image.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import lzma
import subprocess
import sys
import tempfile
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / 'openpilot' / 'common' / 'hardware' / 'comma' / 'agnos.json'
MIRROR = 'http://100.127.177.42:8791'                       # container "agnos-mirror" on DR4L (Tailscale address)
UNRAID = 'root@192.168.1.3'
UNRAID_DIR = '/mnt/user/appdata/agnos-mirror/files'
SSH = ['ssh', '-n', '-o', 'ConnectTimeout=8', '-o', 'BatchMode=yes']


def file_name(url: str) -> str:
  return url.rsplit('/', 1)[-1]


def upstream_urls(partition: dict) -> list[str]:
  """Every link that is not ours, in upstream's order."""
  urls = [partition['url'], *partition.get('fallback_urls', [])]
  return [u for u in dict.fromkeys(urls) if not u.startswith(MIRROR)]


def mirrored(partition: dict) -> dict:
  """The same entry with Unraid first and upstream's links as fallbacks. Pure: used by the test."""
  upstream = upstream_urls(partition)
  return {**partition, 'url': f'{MIRROR}/{file_name(upstream[0])}', 'fallback_urls': upstream}


def on_unraid() -> dict[str, int]:
  out = subprocess.run(SSH + [UNRAID, f'cd {UNRAID_DIR} && stat -c "%s %n" *.xz 2>/dev/null'],
                       capture_output=True, text=True, timeout=30)
  if out.returncode not in (0, 1):
    raise SystemExit(f'Unraid not reachable: {out.stderr.strip()}')
  return {name: int(size) for size, name in (line.split(' ', 1) for line in out.stdout.splitlines())}


def image_hash(path: Path) -> str:
  """sha256 of the decompressed image: what agnos.json calls `hash`."""
  h = hashlib.sha256()
  with lzma.open(path) as f:
    while chunk := f.read(4 * 1024 * 1024):
      h.update(chunk)
  return h.hexdigest()


def fetch(partition: dict, folder: Path) -> Path:
  for url in upstream_urls(partition):
    dst = folder / file_name(url)
    try:
      request = urllib.request.Request(url, headers={'User-Agent': 'curl', 'Accept-Encoding': 'identity'})
      with urllib.request.urlopen(request, timeout=60) as response, open(dst, 'wb') as out:
        while chunk := response.read(4 * 1024 * 1024):
          out.write(chunk)
      if image_hash(dst) == partition['hash'].lower():
        return dst
      print(f"  {partition['name']}: wrong hash from {url.split('/')[2]}")
    except (OSError, lzma.LZMAError) as e:
      print(f"  {partition['name']}: {url.split('/')[2]} failed ({type(e).__name__})")
  raise SystemExit(f"{partition['name']}: no upstream server gave a good image")


def served(name: str) -> bool:
  try:
    with urllib.request.urlopen(f'{MIRROR}/{name}', timeout=10) as response:
      return response.read(6) == b'\xfd7zXZ\x00'
  except OSError:
    return False


def main() -> int:
  parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
  parser.add_argument('--check', action='store_true', help='report only, change nothing')
  args = parser.parse_args()

  manifest = json.loads(MANIFEST.read_text())
  have = on_unraid()
  problems = 0
  with tempfile.TemporaryDirectory(prefix='agnos-mirror-') as tmp:
    for partition in manifest:
      name = file_name(upstream_urls(partition)[0])
      if name not in have:
        if args.check:
          print(f"{partition['name']}: NOT on Unraid ({name[:40]}...)"); problems += 1
          continue
        print(f"{partition['name']}: downloading and verifying")
        image = fetch(partition, Path(tmp))
        subprocess.run(['rsync', '-a', str(image), f'{UNRAID}:{UNRAID_DIR}/'], check=True)
        image.unlink()
      if not served(name):
        print(f"{partition['name']}: on Unraid but {MIRROR} does not serve it (is the agnos-mirror container up?)")
        problems += 1
      elif partition['url'] != mirrored(partition)['url']:
        print(f"{partition['name']}: on Unraid, {'NOT first in agnos.json' if args.check else 'now first in agnos.json'}")
        problems += args.check
      else:
        print(f"{partition['name']}: ok")

  if not args.check and not problems:
    MANIFEST.write_text(json.dumps([mirrored(p) for p in manifest], indent=2) + '\n')
    wanted = {file_name(upstream_urls(p)[0]) for p in manifest}
    # the comma 3 file must carry the same boot and system entries (upstream's test); its own firmware stays upstream's
    c3 = MANIFEST.with_name('agnos-c3.json')
    if c3.is_file():
      entries = json.loads(c3.read_text())
      c3.write_text(json.dumps([mirrored(p) if file_name(upstream_urls(p)[0]) in wanted else p for p in entries], indent=2) + '\n')
    old = sorted(set(have) - wanted)
    if old:
      print('older images still on Unraid (delete by hand when no build needs them): ' + ', '.join(n[:30] for n in old))
  return 1 if problems else 0


if __name__ == '__main__':
  sys.exit(main())
