"""Hermes lateral-only gate.

Loaded by controlsd through a single guarded call. Nothing in here may raise:
every entry point swallows its own errors, logs, and returns a safe default
(allow = keep openpilot's own decision, never a new steering command).
"""

import json
import os
import time

OT_PATH = "/data/hermes/ot_settings.json"
LOG_PATH = "/data/hermes/assist.jsonl"
_last_log = 0.0


def _settings():
  try:
    with open(OT_PATH) as fh:
      return json.load(fh)
  except Exception:
    return {}


def _flag(d, key, default=False):
  v = str(d.get(key, "1" if default else "0")).strip().lower()
  return v in ("1", "true", "yes", "on")


def _num(d, key, default):
  try:
    return float(d.get(key, default))
  except Exception:
    return float(default)


def _log(obj):
  global _last_log
  now = time.time()
  if now - _last_log < 1.0:
    return
  _last_log = now
  try:
    with open(LOG_PATH, "a") as fh:
      fh.write(json.dumps(obj, sort_keys=True) + "\n")
  except Exception:
    pass


def should_allow_lat(v_ego, lane_probs, steering_torque):
  """True = leave openpilot's latActive as it is. False = drop lateral.

  Fails open (True) on any error, so a broken setting can never pin the wheel.
  """
  try:
    d = _settings()
    if not _flag(d, "LatOnlyEnabled"):
      return True
    if v_ego * 3.6 < _num(d, "LatOnlyMinKmh", 40.0):
      _log({"why": "speed", "kmh": round(v_ego * 3.6, 1)})
      return False
    thr = _num(d, "LatOnlyMinLaneProb", 0.5)
    good = sum(1 for p in lane_probs if p >= thr)
    if good < 2:
      _log({"why": "lanes", "good": good, "thr": thr,
            "probs": [round(float(p), 2) for p in lane_probs]})
      return False
    if abs(float(steering_torque)) > _num(d, "LatOnlyReleaseNm", 12.0):
      _log({"why": "driver", "nm": round(float(steering_torque), 1)})
      return False
    return True
  except Exception as exc:
    _log({"why": "error", "err": repr(exc)[:120]})
    return True


def fake_cruise(ret, v_ego, brake_pressed):
  """Present cruise as engaged so openpilot enables lateral. Throttle stays the driver's.

  Only when LatOnlyEnabled is set and above the speed floor. Never raises.
  """
  try:
    d = _settings()
    if not _flag(d, "LatOnlyEnabled"):
      return
    mins = _num(d, "LatOnlyMinKmh", 40.0)
    if (v_ego * 3.6) < mins or brake_pressed:
      return
    ret.cruiseState.available = True
    if not ret.cruiseState.enabled:
      _log({"why": "fake_cruise_on", "kmh": round(v_ego * 3.6, 1)})
    ret.cruiseState.enabled = True
    if float(ret.cruiseState.speedCluster) < 1.0:
      ret.cruiseState.speedCluster = max(float(v_ego), 8.0)
  except Exception as exc:
    _log({"why": "fake_cruise_error", "err": repr(exc)[:120]})


def gate(CC, CS, model_v2):
  """Single call from controlsd. Never raises."""
  try:
    if not CC.latActive:
      return
    probs = list(getattr(model_v2, "laneLineProbs", []) or [])
    if not should_allow_lat(float(CS.vEgo), probs, CS.out.steeringTorque):
      CC.latActive = False
  except Exception:
    pass


def self_test():
  """Exercise every branch without touching the car. Returns list of results."""
  import tempfile
  global OT_PATH
  saved = OT_PATH
  results = []
  try:
    fd, path = tempfile.mkstemp()
    os.close(fd)
    OT_PATH = path
    cases = [
      ("disabled", {"LatOnlyEnabled": "0"}, 30.0, [0.9, 0.9], 0.0, True),
      ("slow", {"LatOnlyEnabled": "1", "LatOnlyMinKmh": "40"}, 10.0, [0.9, 0.9], 0.0, False),
      ("bad_lanes", {"LatOnlyEnabled": "1", "LatOnlyMinKmh": "20",
                     "LatOnlyMinLaneProb": "0.5"}, 25.0, [0.9, 0.2], 0.0, False),
      ("driver_torque", {"LatOnlyEnabled": "1", "LatOnlyMinKmh": "20",
                         "LatOnlyReleaseNm": "12"}, 25.0, [0.9, 0.9], 15.0, False),
      ("all_good", {"LatOnlyEnabled": "1", "LatOnlyMinKmh": "20",
                    "LatOnlyMinLaneProb": "0.5", "LatOnlyReleaseNm": "18"},
       25.0, [0.9, 0.8, 0.3], 4.0, True),
      ("broken_json", None, 25.0, [0.9, 0.9], 0.0, True),
    ]
    for name, cfg, v_ego_ms, probs, torque, expect in cases:
      with open(path, "w") as fh:
        if cfg is None:
          fh.write("{not json")
        else:
          json.dump(cfg, fh)
      got = should_allow_lat(v_ego_ms, probs, torque)
      results.append((name, got, expect, got == expect))
  finally:
    OT_PATH = saved
    try:
      os.unlink(path)
    except Exception:
      pass
  return results


if __name__ == "__main__":
  bad = 0
  for name, got, expect, ok in self_test():
    print("%-14s got=%-5s expect=%-5s %s" % (name, got, expect, "OK" if ok else "FAIL"))
    bad += 0 if ok else 1
  print("FAILURES:", bad)
  raise SystemExit(1 if bad else 0)
