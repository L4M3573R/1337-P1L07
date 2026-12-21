"""Supervise the original Galaxy FRPC route only while a private pairing exists."""

import os
from pathlib import Path
import shutil
import socket
import subprocess
import tempfile
import threading
import time
from collections.abc import Callable

from openpilot.starpilot.galaxy.remote import RemotePairing
from openpilot.starpilot.galaxy.frpc_asset import bundled_frpc_path
from openpilot.starpilot.galaxy.window_scaling import WindowScaling


def frpc_binary() -> str | None:
  override = os.environ.get('STARPILOT_FRPC_BIN')
  if override:
    return override if Path(override).is_file() and os.access(override, os.X_OK) else None
  return bundled_frpc_path() or shutil.which('frpc')


def network_route() -> str | None:
  """The local address used to reach the internet, or None without a route. Sends no packets."""
  try:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
      probe.connect(('1.1.1.1', 53))
      return probe.getsockname()[0]
  except OSError:
    return None


def supervise_tunnel(stop: threading.Event, pairing: RemotePairing, *, remote_port: int = 8084, auth_port: int = 8083,
                     route: Callable[[], str | None] = network_route, scaling: WindowScaling | None = None,
                     interval: float = 1) -> None:
  scaling = scaling if scaling is not None else WindowScaling()
  reconnect = threading.Event()

  # the probe can take seconds, so it stays out of the tunnel loop
  def guard():
    while not stop.wait(interval):
      if scaling.update():
        reconnect.set()

  guard_thread = threading.Thread(target=guard, name='galaxy-window-scaling', daemon=True)
  guard_thread.start()
  process = None
  active_slug = None
  active_route = None
  config_path = None
  next_spawn, retry_s, spawned_at = 0.0, 1.0, 0.0
  try:
    while not stop.wait(interval):
      restart = reconnect.is_set()
      reconnect.clear()
      record = pairing.read()
      slug = record['slug'] if record else None
      current_route = route()
      # A new network (Wi-Fi to hotspot, or the first connection after boot) leaves the old relay connection
      # dead until its keepalive times out; restart the tunnel at once so Galaxy is reachable as soon as the
      # internet is.
      moved = current_route is not None and current_route != active_route
      exited = False
      if process is not None and (restart or slug != active_slug or moved or process.poll() is not None):
        exited = process.poll() is not None and slug == active_slug and not moved and not restart
        if process.poll() is None:
          process.terminate()
          try:
            process.wait(timeout=5)
          except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=2)
        process = None
        active_slug = None
        if config_path is not None:
          Path(config_path).unlink(missing_ok=True)
          config_path = None
      # Without internet frpc fails its login and exits at once; it used to be started again every second for as
      # long as the car was out of coverage (2026-11-17 review). After an exit, wait before the next try: 1 s,
      # doubling to 60 s; a tunnel that stayed up for a minute starts over at 1 s. A network change still restarts
      # it at once.
      now = time.monotonic()
      if exited:
        if now - spawned_at >= 60.0:
          retry_s = 1.0
        next_spawn, retry_s = now + retry_s, min(retry_s * 2.0, 60.0)
      binary = frpc_binary() if slug and process is None and (now >= next_spawn or moved) else None
      if slug and binary and process is None:
        spawned_at = now
        fd, config_path = tempfile.mkstemp(prefix='.frpc-', suffix='.toml', dir=pairing.root)
        os.fchmod(fd, 0o600)
        with os.fdopen(fd, 'w', encoding='utf-8') as stream:
          stream.write(pairing.frpc_config(slug, remote_port, auth_port))
        process = subprocess.Popen([binary, '-c', config_path], stdin=subprocess.DEVNULL,
                                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        active_slug = slug
        active_route = current_route
  finally:
    guard_thread.join(timeout=6)
    if process is not None and process.poll() is None:
      process.terminate()
      try:
        process.wait(timeout=5)
      except subprocess.TimeoutExpired:
        process.kill()
        process.wait(timeout=2)
    if config_path is not None:
      Path(config_path).unlink(missing_ok=True)
