# Agent instructions

`eos-agent` connects the Akkudoktor EOS planner to a battery inverter. It
sends measurements to EOS and applies EOS plans as inverter limits.

## Before behavior changes

Read `docs/design.md`, the interface contract. Use the terms in
`GLOSSARY.md` in code, comments, and commit messages.

## Quality gates

Run these commands from the workspace root. All must pass without
warnings or failures:

```sh
cargo build --workspace
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
```

## Rules

- Use ASD-STE100 Simplified Technical English in code, comments, and
  commit messages.
- Run `cargo fmt --all` before committing.
- Keep `unsafe_code` forbidden. Every crate must inherit workspace
  lints; new crates must join them. Dependency crates keep their own
  unsafe code.
- Libraries use `thiserror` for errors. The binary uses `anyhow` and
  adds context where it helps explain a failure.
- Handle every `Result`: propagate it with `?` or state what failure
  means and handle it. Do not discard a result.
- Production code must not use `unwrap()` or `expect()`.
- Write a failing test before changing behavior. Add tests for each
  behavior using the test type specified in `docs/design.md` § Testing.
- Tests must use no hardware or external network. Use fakes and local
  stub servers as described in `docs/design.md` § Testing.

## Workflow

Implement one part at a time. Write its tests first, implement the change,
then ask a fresh-context subagent to review it against `docs/design.md`
and these rules. Resolve findings and request a re-check. Commit only
when the quality gates pass and the review has no open findings.
