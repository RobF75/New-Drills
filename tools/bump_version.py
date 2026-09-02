Import("env")
import re
from pathlib import Path

PROJECT_DIR = Path(env["PROJECT_DIR"])
VERSION_H = PROJECT_DIR / "include" / "version.h"

text = VERSION_H.read_text()
match = re.search(r'CURRENT_FIRMWARE_VERSION\s+"(\d+)\.(\d+)\.(\d+)"', text)
if not match:
    raise RuntimeError("Could not find CURRENT_FIRMWARE_VERSION in include/version.h")

major, minor, patch = (int(g) for g in match.groups())
new_version = f"{major}.{minor}.{patch + 1}"
VERSION_H.write_text(
    text[:match.start()] + f'CURRENT_FIRMWARE_VERSION "{new_version}"' + text[match.end():]
)
print(f"Bumped firmware version to {new_version}")
