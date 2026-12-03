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

## License

If you contribute, you agree that your contributions are licensed under
`EUPL-1.2 OR MIT OR Apache-2.0`, the same terms as the project. Ports of Acconeer's
Exploration Tool also carry `BSD-3-Clause-Clear` (see `REUSE.toml`).
