"""Inject or remove the Hermes assist gate in controlsd.

The injected code is four lines inside a try/except: if the module is missing
or broken, controlsd behaves exactly as it does today.

    python3 inject_assist.py --check     # report state
    python3 inject_assist.py --apply
    python3 inject_assist.py --remove
"""

import pathlib
import sys

CTRL = pathlib.Path("/data/openpilot/selfdrive/controls/controlsd.py")
ANCHOR = "    CC.longActive = CC.enabled and not any(e.overrideLongitudinal for e in self.sm['onroadEvents']) and self.CP.openpilotLongitudinalControl"
BLOCK = """

    # hermes assist gate - guarded; failures must never stop controlsd
    try:
      import hermes_assist
      hermes_assist.gate(CC, CS, model_v2)
    except Exception:
      pass"""


def state(text):
  return "applied" if "hermes_assist.gate" in text else "clean"


def main():
  text = CTRL.read_text()
  action = sys.argv[1] if len(sys.argv) > 1 else "--check"

  if action == "--check":
    print(state(text))
    return 0

  if action == "--apply":
    if "hermes_assist.gate" in text:
      print("already applied")
      return 0
    if ANCHOR not in text:
      print("anchor not found - refusing to guess")
      return 2
    CTRL.write_text(text.replace(ANCHOR, ANCHOR + BLOCK, 1))
    print("applied")
    return 0

  if action == "--remove":
    if "hermes_assist.gate" not in text:
      print("already clean")
      return 0
    CTRL.write_text(text.replace(BLOCK, "", 1))
    print("removed")
    return 0

  print("unknown action", action)
  return 2


if __name__ == "__main__":
  raise SystemExit(main())
