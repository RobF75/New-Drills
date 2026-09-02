Import("env")
import json
import re
import shutil
from datetime import datetime, timezone
from pathlib import Path

PROJECT_DIR = Path(env["PROJECT_DIR"])
DEST_DIR = Path(r"C:\GitRepos\handheldlive\firmware\98CellDrill")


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


env.AddPostAction("$BUILD_DIR/firmware.bin", copy_firmware)
