# Contributing

## Workflow

1. Create a branch from `main`: `feat/<topic>`, `fix/<topic>` or `docs/<topic>`.
2. Keep one focused change per commit and use [Conventional Commits](https://www.conventionalcommits.org/):
   `feat(control): ...`, `fix(avoid): ...`, `test(hw): ...`, `docs: ...`, `build: ...`, `chore: ...`.
3. Build with PlatformIO before pushing (`pio run`); the CI build must pass.
4. Test on the robot and write the result in the pull request.
5. Add an entry to `CHANGELOG.md`.

## Code style

- English only: code, comments, Serial / OLED / web text, file names.
- 2-space indentation, UTF-8, LF line endings (see `.editorconfig`).
- New parameters must be stored in NVS and appear in the `export` line.
- Keep the tuned values in `USER_CFG` when changing defaults.
- The contest sketch is split into tabs (`a_config.ino` … `l_app.ino`). Keep the letter prefixes: the tools merge the tabs in alphabetical order, which is the order the declarations need.

## Versioning and releases

Releases follow [Semantic Versioning 2.0.0](https://semver.org/) from `1.0.0` (the best-performing contest firmware). Every release is an annotated Git tag `vMAJOR.MINOR.PATCH` on `main` and a GitHub Release.

| Change | Example | New version |
|---|---|---|
| Bug fix, tuned default, documentation of the firmware | corner-lock fix, new `USER_CFG` values | `1.0.1` |
| New behavior that keeps old parameter lines and NVS data working | X-crossing handling, new optional command | `1.1.0` |
| Change that breaks stored parameters, commands or the pin map | renamed command, new NVS layout, new sensor wiring | `2.0.0` |

- `C3.xx` is the internal build name of the contest firmware. It stays in the sketch header and the Serial/web banner (`LINE ROBOT C3.33 v1.0.0`) so logs show which build ran; it is not a release number.
- Release steps:
  1. Test the build on the track and keep the log.
  2. Move the `## [Unreleased]` notes in `CHANGELOG.md` under a new `## [x.y.z] - YYYY-MM-DD` heading and add its link at the bottom of the file.
  3. Update the banner string (`LINE ROBOT C3.xx vx.y.z` in `k_web.ino`) and commit: `chore(release): x.y.z`.
  4. Tag and push: `git tag -a vx.y.z -m "..."`, `git push origin main`, `git push origin vx.y.z`.
  5. Create the GitHub Release from the tag and paste the CHANGELOG section as the notes.
- When a new contest version replaces `src/competition/Robot_Competition`, copy the previous sketch to `src/archive/Robot_Competition_<build>/` first.

## Line endings

All text files use LF (`.gitattributes` and `.editorconfig`). After cloning on Windows nothing needs to be set; if Git ever shows every line of a file as changed, run `git add --renormalize .` and commit.
