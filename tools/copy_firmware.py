Import("env")
import json
import re
import shutil
from datetime import datetime, timezone
from pathlib import Path

PROJECT_DIR = Path(env["PROJECT_DIR"])
# FactreeTech production (2026-12-02): the frontend repo's public/firmware,
# served at https://tech.factree.com.au/firmware/98CellDrill/ once the
# frontend is deployed to production. Commit and push the two files there.
# The folder name must match otaVersionUrl in src/main.cpp: a wrong one does
# not 404, the site answers with index.html.
DEST_DIR = PROJECT_DIR.parent / "HHjsFrontEnd" / "public" / "firmware" / "98CellDrill"

# TEMPORARY bridge: drills on 1.0.37 or earlier still check the legacy
# hh.factree.com.au (handheldlive). Each build is also put there, with a
# version.json pointing at the legacy copy, so they pick up the build that
# moves them to production. Delete this, and the folder in handheldlive, once
# every drill shows 1.0.38 or later.
LEGACY_DIR = PROJECT_DIR.parent / "handheldlive" / "firmware" / "98CellDrill"
LEGACY_URL = "http://hh.factree.com.au/firmware/98CellDrill/firmware.bin"


def read_firmware_version():
    version_h = (PROJECT_DIR / "include" / "version.h").read_text()
    match = re.search(r'CURRENT_FIRMWARE_VERSION\s+"([^"]+)"', version_h)
    if not match:
        raise RuntimeError("Could not find CURRENT_FIRMWARE_VERSION in include/version.h")
    return match.group(1)


def copy_firmware(source, target, env):
    build_dir = Path(env.subst("$BUILD_DIR"))
    firmware_bin = build_dir / "firmware.bin"
    version_json_path = PROJECT_DIR / "version.json"

    # Keep version.json's version in lockstep with version.h so the machine's
    # OTA check (which compares this file against its compiled-in version)
    # actually sees a change when the firmware is bumped.
    version_data = json.loads(version_json_path.read_text())
    version_data["version"] = read_firmware_version()
    version_data["build_date"] = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    version_json_path.write_text(json.dumps(version_data, indent=2) + "\n")

    DEST_DIR.mkdir(parents=True, exist_ok=True)
    shutil.copy2(firmware_bin, DEST_DIR / "firmware.bin")
    shutil.copy2(version_json_path, DEST_DIR / "version.json")
    print(f"Copied firmware.bin and version.json ({version_data['version']}) to {DEST_DIR}")

    if LEGACY_DIR.parent.exists():
        LEGACY_DIR.mkdir(parents=True, exist_ok=True)
        shutil.copy2(firmware_bin, LEGACY_DIR / "firmware.bin")
        legacy = dict(version_data, firmware_url=LEGACY_URL)
        (LEGACY_DIR / "version.json").write_text(json.dumps(legacy, indent=2) + "\n")
        print(f"Also copied to the legacy host folder {LEGACY_DIR} (bridge for old drills)")


env.AddPostAction("$BUILD_DIR/firmware.bin", copy_firmware)
