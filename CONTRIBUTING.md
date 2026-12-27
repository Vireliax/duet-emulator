# Contributing to Duet

Duet is an original emulator. Contributions are welcome when they respect the scope, licensing, and clean-room rules below.

## Ground rules

1. **Do not copy emulator implementations.** melonDS, DSperate, DraStic, and other emulators are references for behavior, specifications, and test comparisons. Do not paste or mechanically translate their source into Duet. Cite the public hardware or behavior reference behind a change.
2. **No proprietary material.** Never commit or link Nintendo BIOS, firmware, commercial ROMs, encryption keys, or unauthorized test-ROM binaries.
3. **Keep changes focused.** Separate core changes, frontend changes, and refactors where practical.
4. **Be honest about validation.** State what was built and tested, on which device/toolchain, and what remains unverified.
5. **Licensing:** by contributing, you agree that your contribution is provided under GPL-3.0-or-later and that you have the right to submit it. New dependencies require a license check and maintainer approval.

## Scope for the foundation stage

The project is establishing its repository, build path, and architecture. Do not add CPU, graphics, wireless, or emulator implementation code yet unless an issue explicitly asks for it.

## Development setup

Requirements are listed in [README.md](README.md). Build the debug app with:

```bash
./gradlew :app:assembleDebug
```

Before opening a pull request:

- build the affected targets;
- run relevant tests or explain why none exist yet;
- keep the APK out of commits;
- update `CHANGELOG.md` under `## [Unreleased]` when the change is user-visible;
- avoid version or release edits unless you are the release maintainer.

## Branches and commits

- `main` is the stable integration branch.
- Use short-lived branches named `feat/<topic>`, `fix/<topic>`, `docs/<topic>`, `refactor/<topic>`, `perf/<topic>`, or `chore/<topic>`.
- Use Conventional Commits: `feat:`, `fix:`, `docs:`, `refactor:`, `perf:`, `test:`, `build:`, `ci:`, or `chore:`. A scope is optional, for example `docs(architecture): clarify scheduler boundaries`.
- Never rewrite shared history or force-push `main`.

## Pull requests

A useful pull request explains:

- the problem and the chosen approach;
- why it fits the constraints in `PROJECT_REPORT.md` and `docs/architecture.md`;
- how correctness was checked;
- performance measurements, if the change claims a performance benefit;
- any license or platform impact.

## Release process

Maintainers update `duet.version` and `duet.versionCode` in `gradle.properties`, add a dated changelog section, commit, and push a matching `vX.Y.Z` tag. The tag workflow rechecks the version, builds the APK, and creates the GitHub Release. Signing secrets are never committed. If a release check fails, no release is published.
