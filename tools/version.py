# SPDX-License-Identifier: GPL-3.0-or-later
"""PlatformIO script: tells firmware-esp8266/version.h which commit is being built.

hx-1.0.0                 release
hx-1.0.0-dev-gabc1234    commit abc1234, before release hx-1.0.0
hx-1.0.0-5-gabc1234      commit abc1234, 5 commits after release hx-1.0.0
...-dirty                sources were changed after the commit
hx-1.0.0-source          built without git
"""
import os
import re
import subprocess

Import("env")  # noqa: F821

ROOT = os.path.abspath(os.path.join(env.subst("$PROJECT_DIR"), ".."))  # noqa: F821
FOLDER = os.path.join(ROOT, "firmware-esp8266")


def git(*args):
    return subprocess.run(["git", "-C", ROOT, *args], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                          universal_newlines=True, check=True).stdout.strip()


def suffix(version):
    try:
        # sources without .git inside of another repository
        if os.path.normcase(os.path.realpath(git("rev-parse", "--show-toplevel"))) != os.path.normcase(os.path.realpath(ROOT)):
            return "-source"
        dirty = "-dirty" if git("status", "--porcelain", "--untracked-files=no") else ""
        commit = "g" + git("rev-parse", "--short=7", "HEAD")
    except (OSError, subprocess.CalledProcessError):
        return "-source"
    try:
        count = git("rev-list", "--count", "refs/tags/" + version + "..HEAD")
    except subprocess.CalledProcessError:
        return "-dev-" + commit + dirty
    return ("" if count == "0" else "-" + count + "-" + commit) + dirty


def main():
    with open(os.path.join(FOLDER, "version.h"), encoding="utf-8") as f:
        version = re.search(r'#define ELRS_RX_VERSION "([^"]+)"', f.read()).group(1)
    text = '#define ELRS_RX_SUFFIX "' + suffix(version) + '"\n'
    path = os.path.join(FOLDER, "build", "version_suffix.h")
    try:
        with open(path, encoding="utf-8") as f:
            old = f.read()
    except OSError:
        old = None
    if text != old:                       # otherwise nothing has to be compiled again
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w", encoding="utf-8", newline="\n") as f:
            f.write(text)
    print("Version: " + version + text.split('"')[1])


main()
