"""Read openpilot rlogs with the fork's own schema (copied into ./schema), no openpilot install needed."""
import json
from pathlib import Path

import capnp
import zstandard

SCHEMA = Path(__file__).resolve().parent / 'schema'
capnp.remove_import_hook()
log = capnp.load(str(SCHEMA / 'log.capnp'), imports=[str(SCHEMA)])


def events(path):
  with open(path, 'rb') as f:
    data = zstandard.ZstdDecompressor().stream_reader(f).read()
  reader = iter(log.Event.read_multiple_bytes(data, traversal_limit_in_words=2**63 - 1))
  while True:
    try:
      yield next(reader)
    except StopIteration:
      return
    except capnp.KjException:
      return  # a log cut off at power-down ends with a partial message


def feature_event(message: str, feature: str) -> dict | None:
  """The kwargs of a cloudlog.event('starpilot_feature', feature=...) line, if this logMessage is one."""
  if f'"{feature}"' not in message:
    return None
  try:
    doc = json.loads(message)
  except ValueError:
    return None
  msg = doc.get('msg') if isinstance(doc, dict) else None
  if not isinstance(msg, dict):
    return None
  msg = {k.split('$', 1)[0]: v for k, v in msg.items()}  # swaglog tags keys with a type suffix ("mode$s")
  if msg.get('event') == 'starpilot_feature' and msg.get('feature') == feature:
    return msg
  return None
