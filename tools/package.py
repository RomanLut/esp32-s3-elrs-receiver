#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Collects built firmware for a release. Used by ../.github/workflows/build.yml, works on a PC too. See ../doc/releases.md

package.py list                         devices, JSON
package.py device ID PARTS              copy the files of one built device to PARTS/ID
package.py site PARTS SITE              site with the page for flashing from the browser
package.py pages SITE                   page of an existing site again, from tools/web
package.py release PARTS SITE OUT       files for the release
package.py notes                        text of the release, from CHANGELOG.md
package.py check TAG                    fails if the tag is not the version in the sources
"""
import base64
import hashlib
import html
import io
import json
from pathlib import Path
import re
import shutil
import struct
import sys
import tarfile
import urllib.request
import zipfile

ROOT = Path(__file__).resolve().parent.parent
DEVICES = json.loads((ROOT / "tools/devices.json").read_text(encoding="utf-8"))
PROJECT_URL = "https://github.com/RomanLut/esp32-s3-elrs-receiver"

# https://github.com/esphome/esp-web-tools, Apache-2.0
WEB_TOOLS_URL = "https://registry.npmjs.org/esp-web-tools/-/esp-web-tools-10.5.2.tgz"
WEB_TOOLS_SHA512 = "i5qsHv1bnrb/9gmKEN7qIaDTMOMy6OctrgFVXStrU2s79erY2Z7IKydveNk0eDhQTarfwyR4eXspOUIF6kYawg=="

# upper half of byte 3 in the header of a program. The browser writes it as it is, only esptool corrects it
FLASH_SIZE = {("ESP8266", 1): 2, ("ESP8266", 4): 4, ("ESP32", 4): 2}


def source_version():
    text = (ROOT / "firmware-esp8266/version.h").read_text(encoding="utf-8")
    return re.search(r'#define ELRS_RX_VERSION "([^"]+)"', text).group(1)


def firmware_version(path):
    """Version with the commit, as the web page of the receiver shows it."""
    found = set(re.findall(re.escape(source_version().encode()) + rb"[-\w]*", path.read_bytes()))
    if len(found) != 1:
        sys.exit(f"{path}: one version expected, found {found}")
    return found.pop().decode()


def partitions(path):
    data = path.read_bytes()
    result = {}
    for i in range(0, len(data), 32):
        if data[i:i + 2] != b"\xaa\x50":
            break
        offset, size = struct.unpack("<II", data[i + 4:i + 12])
        result[data[i + 12:i + 28].rstrip(b"\0").decode()] = (offset, size)
    return result


def copy_device(device_id, parts):
    device = next(d for d in DEVICES if d["id"] == device_id)
    build = ROOT / device["project"] / "build/pio/build" / device["env"]
    out = parts / device_id
    shutil.rmtree(out, ignore_errors=True)
    out.mkdir(parents=True)
    images = [("firmware.bin", 0)]
    if device["chip"] == "ESP32":
        table = partitions(build / "partitions.bin")
        images = [("bootloader.bin", 0x1000), ("partitions.bin", 0x8000),
                  ("ota_data_initial.bin", table["otadata"][0]), ("firmware.bin", table["ota_0"][0])]
        if (build / "firmware.bin").stat().st_size > table["ota_0"][1]:
            sys.exit(f"{device_id}: the firmware is too big")
    for name, _ in images:
        shutil.copy(build / name, out)
    head = (out / images[0][0]).read_bytes()[:4]
    if head[0] != 0xE9 or head[3] >> 4 != FLASH_SIZE[device["chip"], device["flash_mb"]]:
        sys.exit(f"{device_id}: {images[0][0]} is not made for {device['flash_mb']} MB of flash")
    info = {**device, "version": firmware_version(out / "firmware.bin"),
            "images": [{"path": name, "offset": offset} for name, offset in images]}
    (out / "info.json").write_text(json.dumps(info, indent=1))
    print(device_id, info["version"])


def load_parts(parts):
    result = [json.loads((parts / d["id"] / "info.json").read_text()) for d in DEVICES]
    versions = {d["version"] for d in result}
    if len(versions) != 1:
        sys.exit(f"different versions: {versions}")
    return result, versions.pop()


def web_tools(out):
    with urllib.request.urlopen(WEB_TOOLS_URL, timeout=60) as response:
        data = response.read()
    if base64.b64encode(hashlib.sha512(data).digest()).decode() != WEB_TOOLS_SHA512:
        sys.exit("esp-web-tools: wrong checksum")
    out.mkdir()
    with tarfile.open(fileobj=io.BytesIO(data)) as tar:
        for member in tar.getmembers():
            name = Path(member.name)
            if member.isfile() and (name.parent.as_posix() == "package/dist/web" or member.name == "package/LICENSE"):
                (out / name.name).write_bytes(tar.extractfile(member).read())


def make_site(parts, site):
    """Firmware of PARTS, with the page of tools/web."""
    devices, version = load_parts(parts)
    shutil.rmtree(site, ignore_errors=True)
    site.mkdir(parents=True)
    web_tools(site / "esp-web-tools")
    for device in devices:
        out = site / "firmware" / device["id"]
        out.mkdir(parents=True)
        for image in device["images"]:
            shutil.copy(parts / device["id"] / image["path"], out)
        (out / "manifest.json").write_text(json.dumps({
            "name": f"ELRS receiver for {device['board']}",
            "version": version,
            "new_install_prompt_erase": True,    # without it the settings are erased
            "new_install_improv_wait_time": 0,
            "builds": [{"chipFamily": device["chip"], "parts": device["images"]}],
        }, indent=1))
    (site / "version.txt").write_text(version + "\n")
    render_page(site)


def render_page(site):
    """Page of tools/web for the firmware which is in SITE. Used again when only the page is changed."""
    version = (site / "version.txt").read_text().strip()
    page = (ROOT / "tools/web/index.html").read_text(encoding="utf-8")
    (site / "index.html").write_text(page.replace("{{VERSION}}", html.escape(version)), encoding="utf-8")
    print("site", version)


def make_release(parts, site, out):
    devices, version = load_parts(parts)
    shutil.rmtree(out, ignore_errors=True)
    out.mkdir(parents=True)
    for device in devices:
        folder = parts / device["id"]
        name = f"{device['id']}-{version}"
        shutil.copy(folder / "firmware.bin", out / f"{name}.bin")
        if device["chip"] == "ESP32":
            image = bytearray()
            for item in device["images"]:
                image += b"\xff" * (item["offset"] - len(image)) + (folder / item["path"]).read_bytes()
            (out / f"{name}-full.bin").write_bytes(image)
    with zipfile.ZipFile(out / f"web-flasher-{version}.zip", "w", zipfile.ZIP_DEFLATED) as z:
        for path in sorted(site.rglob("*")):
            if path.is_file():
                z.write(path, path.relative_to(site).as_posix())
    sums = "".join(f"{hashlib.sha256(p.read_bytes()).hexdigest()}  {p.name}\n" for p in sorted(out.iterdir()))
    (out / "SHA256SUMS.txt").write_text(sums, newline="\n")
    print("release", version, len(list(out.iterdir())), "files")


def notes():
    version = re.sub(r"-rc\d+$", "", source_version())
    text = (ROOT / "CHANGELOG.md").read_text(encoding="utf-8").replace("\r\n", "\n")
    found = re.search(rf"^## {re.escape(version)}(?![-.\w])[^\n]*\n(.*?)(?=^##? |\Z)", text, re.S | re.M)
    if not found or not found.group(1).strip():
        sys.exit(f"CHANGELOG.md has no text for {version}")
    # links to files of the project do not work in the text of a release
    body = re.sub(r"\]\(/?(?!https?:)", f"]({PROJECT_URL}/blob/{source_version()}/", found.group(1).strip())
    return body + "\n\n" + (ROOT / "tools/web/release_files.md").read_text(encoding="utf-8")


def main():
    command, args = (sys.argv[1] if len(sys.argv) > 1 else ""), [Path(a) for a in sys.argv[2:]]
    if command == "list":
        print(json.dumps([{k: d[k] for k in ("id", "project", "env")} for d in DEVICES]))
    elif command == "device" and len(args) == 2:
        copy_device(sys.argv[2], args[1])
    elif command == "site" and len(args) == 2:
        make_site(*args)
    elif command == "pages" and len(args) == 1:
        render_page(args[0])
    elif command == "release" and len(args) == 3:
        make_release(*args)
    elif command == "notes":
        sys.stdout.reconfigure(encoding="utf-8")
        print(notes())
    elif command == "check" and len(args) == 1:
        if sys.argv[2] != source_version():
            sys.exit(f"tag {sys.argv[2]}, but the version in the sources is {source_version()}")
        notes()
    else:
        sys.exit(__doc__)


if __name__ == "__main__":
    main()
