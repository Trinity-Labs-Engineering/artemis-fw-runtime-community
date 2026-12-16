# Contributing to artemis-fw-runtime

Use [the Trinity project](https://github.com/Trinity-Labs-Engineering/artemis-fw-runtime-community). Start from `dev` for everyday development or `main` for release fixes. Designated Trinity maintainers may push directly to either branch. Keep history linear and avoid force pushes and branch deletion.

Everyone else can fork this repository, fetch the chosen Trinity branch, and create a topic branch from it. If you want to contribute, open a pull request from that topic to the same branch of `Trinity-Labs-Engineering/artemis-fw-runtime-community`. Include what changed and how you tested it. Sharing your changes upstream is optional. If private forking is unavailable, keep a local topic branch for review and respect the repository's access restrictions.

For nested changes, start with the innermost project. After acceptance, pin that commit in its parent. Repeat through the OS and refresh the source lock, revision inventory and affected notices. Keep fork URLs out of shared gitlinks. Houston always pins the runtime branch of the artwork project. See the [OS workflow](https://github.com/Trinity-Labs-Engineering/artemis-os-community/blob/main/DOCS/DEV.md).
