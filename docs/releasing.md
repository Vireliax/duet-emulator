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
10. The **Android Release** workflow validates the tag/version/changelog/versionCode progression, checks the signing secrets, builds and verifies the release-signed APK, and creates the GitHub Release with notes and artifacts. Watch it to completion.
11. Verify the release URL, APK asset, checksum file, and rendered changelog. Report the actual result.

## Release signing

Public releases are built with `:app:assembleRelease` and signed with a maintainer-held release keystore supplied through repository secrets. The keystore and passwords never live in the repository or workflow file. The **Android Release** workflow requires these repository secrets:

| Secret | Purpose |
|---|---|
| `DUET_RELEASE_KEYSTORE_BASE64` | Base64 encoding of the release keystore (`base64 -w0 release.keystore`) |
| `DUET_RELEASE_KEYSTORE_PASSWORD` | Keystore password |
| `DUET_RELEASE_KEY_ALIAS` | Signing key alias |
| `DUET_RELEASE_KEY_PASSWORD` | Signing key password |

The workflow fails with a clear error before building if any secret is missing, for example `Repository secret for KEYSTORE_BASE64 is not configured`, and prints the required secret names. It decodes the keystore into `$RUNNER_TEMP`, removes it in an `always()` step, verifies the APK with `apksigner verify --print-certs` (failing if it is debug-signed), checks `versionCode` with `aapt2 dump badging` against `duet.versionCode`, and stages `duet-vX.Y.Z-arm64-v8a.apk` with `SHA256SUMS.txt`.

The workflow also refuses to release unless `duet.versionCode` is strictly greater than the `duet.versionCode` of the previous `v*` tag. Locally, a release Gradle task fails clearly when `DUET_RELEASE_STORE_FILE`, `DUET_RELEASE_STORE_PASSWORD`, `DUET_RELEASE_KEY_ALIAS`, and `DUET_RELEASE_KEY_PASSWORD` are not set as environment variables or Gradle properties; debug builds need no signing credentials.

### Updating an installed APK

Earlier `0.x` releases were debug APKs signed by an ephemeral GitHub runner debug keystore, so every run had a different certificate. Android rejected in-place updates with `INSTALL_FAILED_UPDATE_INCOMPATIBLE` even though `applicationId`, `versionCode`, and ABI were unchanged. With a stable release keystore, release-signed builds using the same key update in place as long as `versionCode` increases. The first release-signed build cannot install over a debug-signed installation because the signing certificate differs: uninstall the old debug APK once, then install the release APK. Debug builds (for testing) likewise cannot update a release installation or be updated by one.

## Safety rules

- Never force-push, rewrite shared history, or overwrite an existing release or tag.
- Never expose, replace, or commit signing credentials or keystore files.
- Never publish when the build or required validation failed.
- Release APKs are signed with the release keystore supplied through repository secrets. Debug APKs remain debug-signed and are for testing only.
- A partially failed tag/release is reported to the maintainer, not hidden or replaced silently.
