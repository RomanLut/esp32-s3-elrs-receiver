# Releases

For maintainers of this fork.

## Versions

The receivers for ESP-01S, D1 mini and ESP32 have one version, `hx-MAJOR.MINOR.PATCH`. The prefix keeps it apart from the `v0.x.y` versions of the original project. The tag in git has the same name.

It is defined in [version.h](../firmware-esp8266/version.h) and nowhere else. The receiver shows it at the top of its web page:

| Shown | Meaning |
|---|---|
| `hx-1.0.0` | release |
| `hx-1.0.0-rc1` | release candidate |
| `hx-1.0.0-dev-gabc1234` | commit abc1234, before release hx-1.0.0 |
| `hx-1.0.0-5-gabc1234` | commit abc1234, 5 commits after release hx-1.0.0 |
| `...-dirty` | sources were changed after the commit |
| `hx-1.0.0-source` | built without git, or not with PlatformIO |

## Automatic builds

Each push runs the PC tests and builds all boards in [devices.json](../tools/devices.json). Download the files in GitHub: Actions, the run, artifact `firmware`.

The [flashing page](https://romanlut.github.io/esp32-s3-elrs-receiver/) is made from [tools/web](../tools/web). The Pages workflow updates it when

- a release is published: with the firmware of this release,
- the page is changed on `main`: with the same firmware,
- `main` is built and there is no release yet: with this build, marked as a development build.

Required once, in the repository on GitHub:

- Actions: enable the workflows. GitHub switches them off in forks.
- Settings, Pages: Source: GitHub Actions.
- Settings, Environments, github-pages, Deployment branches and tags: `main`, and a tag rule `hx-*`.

## How to make a release

1. Merge everything to `main`. Update [CHANGELOG.md](../CHANGELOG.md).
2. Set `ELRS_RX_VERSION` to `hx-1.0.0-rc1`, commit, push. Create and push the tag `hx-1.0.0-rc1`.
3. GitHub builds the firmware and creates a draft of the release. Publish it. It is marked as a pre-release.
4. Actions, Pages, Run workflow, tag `hx-1.0.0-rc1`: now the page flashes the release candidate, and says so.
5. Test these files, see below. If something has to be changed, repeat with `rc2`.
6. Set `ELRS_RX_VERSION` to `hx-1.0.0` and the date in CHANGELOG.md. Change nothing else. Commit, push, tag `hx-1.0.0`.
7. Check the draft and publish it. The flashing page is updated automatically.

## Tests before a release

- [ ] All jobs in GitHub have passed.
- [ ] Each board, erased and flashed from the page: it sets up its Wi-Fi network, and its page shows the new version.
- [ ] Each board, bound: channels, telemetry, no channel frames when the transmitter is off, connection again when it is on.
- [ ] Each board, flashed from the page without erasing: the binding is kept.
- [ ] Each board, updated on its own web page with the file of the release: the binding is kept.
