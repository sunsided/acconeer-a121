# Contributing to acconeer-a121

This file describes the setup of the repository. It also describes what a change needs
before a merge.

## Setup

1. Install Rust with [rustup](https://rustup.rs/). The workspace declares its MSRV
   (`rust-version`) in `Cargo.toml`. Add the embedded targets:
   `rustup target add thumbv6m-none-eabi thumbv7em-none-eabihf`.
2. Install [Task](https://taskfile.dev/installation/). Run `task` to list the commands.
3. Optional tools: if a task needs a tool that is missing, the task tells you.
   [cargo-deny](https://github.com/EmbarkStudios/cargo-deny),
   [cargo-hack](https://github.com/taiki-e/cargo-hack),
   [cargo-semver-checks](https://github.com/obi1kenobi/cargo-semver-checks),
   [typos](https://github.com/crate-ci/typos) and [uv](https://docs.astral.sh/uv/) (for
   `reuse`, actionlint and zizmor).
4. The Acconeer SDK is licensed. Never commit it, and never add it to CI. Only
   `task xfw:build` and `task xfw:run` need it.

## Everyday commands

| Command | What it does |
|---|---|
| `task test` | Runs the tests and doctests with all features |
| `task lint` | Runs clippy (pedantic), the separator ban and typos |
| `task fmt` | Formats the code |
| `task docs` | Builds the docs with private items. It treats warnings as errors |
| `task ci` | Runs all CI checks, firmware included. Run it before you open a PR |

## Code style

- Every item has a doc comment. This includes private items.
- Do not use `mod.rs`. Use `foo.rs` plus `foo/`.
- Do not use `// ----` separator comments. Split the file into modules instead.
- `clippy::pedantic` must pass. If a lint is wrong in one place, put
  `#[expect(lint, reason = "...")]` on that item. Never use `#[allow]`.

## Branches, commits and pull requests

This repository uses **GitHub Flow**:

- `main` is always ready for a release.
- Do the work on `feature/<topic>` branches. Use feature branches for bug fixes too.
- Open a PR into `main`. CI must be green.

Write commit subjects in the **imperative mood**: "Add parser for pair lists", not
"Added ..." or `feat: ...`. Keep the subject to 72 characters or fewer, without a final
period. Explain *why* in the body.

## Releases

[release-plz](https://release-plz.dev/) does the releases (`release-plz.toml`). The
published crates are `a121`, `a121-dsp`, `xm125` and `xm125-registers`. Each has its own
version and `CHANGELOG.md`. `a121-rss`, `xm125-sim` and `radar` are never released, and
`a121-rss` must never be published: it links Acconeer's licensed RSS library.

1. Each merge to `main` updates a release PR (branch `release-plz-*`, title "Release ...").
   It bumps the changed crates and adds a changelog section built from the commit subjects.
2. Review that PR. Merge any hand-written notes under `## Unreleased` into the new section,
   and edit the entries where needed.
3. Merging it tags each released crate (`<crate>-vX.Y.Z`) and creates a GitHub Release. Each
   tag starts `publish-crates-io.yml`, which publishes that crate through crates.io trusted
   publishing, in the protected `crates-io` environment.

Versions follow [Semantic Versioning 2.0](https://semver.org/spec/v2.0.0.html), as Cargo
implements it. In `0.x`, a minor bump is a breaking change. A subject that starts with
Break, Change, Rename, Replace, Remove, Drop or Delete, a `BREAKING CHANGE:` line in the
body, or an API break that cargo-semver-checks finds makes a minor bump. Everything else is
a patch bump. `task release:preview` shows what the next release PR would contain.

If a publish fails, the tag stays. Fix the cause, then re-run the failed workflow job. Do
not delete and recreate the tag.

## License

If you contribute, you agree that your contributions are licensed under
`EUPL-1.2 OR MIT OR Apache-2.0`, the same terms as the project. Ports of Acconeer's
Exploration Tool also carry `BSD-3-Clause-Clear` (see `REUSE.toml`).
