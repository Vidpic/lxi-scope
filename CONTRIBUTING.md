# Contributing

## Checks

CI ([.github/workflows/ci.yml](.github/workflows/ci.yml)) runs:

```sh
cargo fmt --all --check
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
RUSTDOCFLAGS="-D warnings" cargo doc --workspace --no-deps
cargo package --workspace
cargo deny check
```

plus a nightly docs.rs build and a check with the `rust-version` from
`Cargo.toml`. Hardware tests need a scope, see
[docs/hardware-checks.md](docs/hardware-checks.md).

## Code

- Every public item has docs (`missing_docs`). Driver facts cite the
  manual and its `pdftotext -layout` line ([docs/manuals.md](docs/manuals.md)).
- A new family goes into `family.rs`, the driver's feature table,
  [docs/drivers.md](docs/drivers.md) (`cargo run -p lxi-scope --example features`)
  and [docs/manuals.md](docs/manuals.md).
- Record user-visible changes in [CHANGELOG.md](CHANGELOG.md) under
  `[Unreleased]`.

## Commits

[Conventional Commits](https://www.conventionalcommits.org/): `feat(rigol): …`,
`fix(transport): …`, `docs: …`, `ci: …`.

## Releases

Both crates share one version and one tag `v<version>`.
[cargo-release](https://github.com/crate-ci/cargo-release) bumps the
version, dates the changelog, commits, tags and pushes; the tag starts
[release.yml](.github/workflows/release.yml), which publishes both crates
and creates the GitHub release from the changelog:

```sh
cargo release minor            # dry run
cargo release minor --execute
```

Publishing needs the repository secret `CARGO_REGISTRY_TOKEN`.
