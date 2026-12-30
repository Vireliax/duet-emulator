# Release workflow

This is the maintainer checklist behind the instruction **“Push the update.”** The maintainer does not edit versions or changelogs by hand.

## Release-notes convention

Every milestone merge and every tagged release updates `CHANGELOG.md` using the same two-layer structure, so ordinary users can understand what changed without reading implementation detail:

1. **`### Highlights` first.** Open the `[Unreleased]` or dated version section with a short plain-language summary written for players and end users. Explain what changed, what it lets them do now, and why they should care. Avoid internal class names, file paths, register names, and unexplained abbreviations here. Say plainly when something is experimental, incomplete, or still cannot do what users might expect (for example, files users must supply themselves or features that are not wired up yet).
2. **Technical detail second.** Below the highlights, use the standard Keep a Changelog sections (`Added`, `Changed`, `Fixed`, `Removed`, `Notes`) for exact APIs, classes, behavior, diagnostics, tests, and documented limitations. This is where identifiers, paths, and contract details belong.
3. **Honesty over optimism.** Never describe planned, simulated, or synthetic-fixture behavior as commercial-game compatibility. Mention unverified areas, missing hardware, and test evidence in plain language in the highlights and precisely in the technical notes.
4. **Same structure for every size of change.** Small releases may use a single highlight sentence, but they still keep the plain-language summary separate from technical detail. Link to the relevant `docs/` page when a feature has a fuller reference.

The `[Unreleased]` section is kept up to date as milestones merge, so preparing a release is only a matter of moving that content into the dated version section and setting the version.

## Version rules

`gradle.properties` is the source of truth:

- `duet.version` follows Semantic Versioning and remains on `0.x.x` during early development.
- `duet.versionCode` is a positive integer incremented on every release.
- Patch = fixes and small corrections; minor = new functionality; major = breaking changes.
- The Git tag is exactly `v` + `duet.version`.

## “Push the update” checklist

1. Inspect the worktree, full diff, recent history, open pull requests, and pending changes. Do not include unrelated work.
2. Review relevant tests and CI/build status. Run the cheapest meaningful validation available.
3. Choose the version increment from the actual changes.
4. Update `duet.version` and `duet.versionCode` together.
5. Add a dated `## [x.y.z] - YYYY-MM-DD` section at the top of `CHANGELOG.md` (below `[Unreleased]`). Follow the release-notes convention above: a plain-language `### Highlights` summary first, then concise technical `Added`/`Changed`/`Fixed`/`Removed`/`Notes` sections.
6. Commit the release preparation with a conventional message, for example `chore(release): prepare v0.2.0`.
7. Push `main` to `origin` and wait for the **Android CI** run to succeed.
8. If validation fails, stop. Fix the problem or report it; do not tag or publish.
9. Create and push an annotated tag: `git tag -a vX.Y.Z -m "Duet vX.Y.Z"` then `git push origin vX.Y.Z`.
10. The **Android Release** workflow validates the tag/version/changelog, builds the APK, and creates the GitHub Release with notes and artifacts. Watch it to completion.
11. Verify the release URL, APK asset, checksum file, and rendered changelog. Report the actual result.

## Safety rules

- Never force-push, rewrite shared history, or overwrite an existing release or tag.
- Never expose, replace, or commit signing credentials.
- Never publish when the build or required validation failed.
- The current public APK is debug-signed for `0.x` testing. Production signing must use repository secrets configured by the owner before it is introduced.
- A partially failed tag/release is reported to the maintainer, not hidden or replaced silently.
