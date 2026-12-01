#!/usr/bin/env python3
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent / "urmoco"
MANIFEST = ROOT / "blender_manifest.toml"

wheels = sorted(p.relative_to(ROOT).as_posix() for p in (ROOT / "wheels").glob("*.whl"))
if not wheels:
    sys.exit("No wheels found in urmoco/wheels")

new_list = "wheels = [\n" + "".join(f'  "./{w}",\n' for w in wheels) + "]"

text = MANIFEST.read_text()
text, count = re.subn(r"^wheels = \[.*?^\]", new_list, text, count=1, flags=re.S | re.M)
if count == 0:
    sys.exit(f"No 'wheels = [...]' block found in {MANIFEST}")

MANIFEST.write_text(text)
