# Maintenance and contribution policy

Duet is publicly open-source, but it is independently maintained by its owner, with Freecode assisting. Outside contributions and pull requests are not accepted.

The repository remains public under `GPL-3.0-or-later` (see [LICENSE](LICENSE)). You are free to view, fork, and redistribute it under the terms of that license.

The project's clean-room and dependency rules still apply to all development:

1. **Do not copy emulator implementations.** melonDS, DSperate, DraStic, and other emulators are references for behavior, specifications, and test comparisons only. Do not paste or mechanically translate their source into Duet. Cite the public hardware or behavior reference behind a change.
2. **No proprietary material.** Never commit or link Nintendo BIOS, firmware, commercial ROMs, encryption keys, or unauthorized test-ROM binaries.
3. **Be honest about validation.** State what was built and tested, on which device/toolchain, and what remains unverified.
4. **Licensing.** New dependencies require a license check and maintainer approval.
5. **Release notes.** Every milestone merge and release follows the two-layer convention in [docs/releasing.md](docs/releasing.md): a plain-language user summary (`### Highlights`) first, technical detail separate, and no overstated compatibility claims.
