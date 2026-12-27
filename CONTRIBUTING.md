# Contributing

## Development

Install Rust 1.98 or newer, Node 26 and pnpm 12. Linux builds use mold
(`sudo apt-get install mold`). Run `pnpm install --frozen-lockfile` and
`pnpm build` before starting the setup UI or running its integration tests.
Development builds serve `setup/assets/web` from disk, so you can rebuild the UI
and refresh the browser without recompiling Rust. Release builds embed that
directory at compile time.

```sh
cargo test --manifest-path runtime/Cargo.toml --locked --all-features
cargo test --manifest-path setup/native/Cargo.toml --locked --all-features
cargo run --manifest-path setup/native/Cargo.toml --no-default-features -- setup
```

Omit `--no-default-features` when developing the `so101 update` command.

## CI scope

Jog runs trusted Linux x64 checks and builds. GitHub hosts fork checks,
macOS and Windows builds, and the job that publishes release assets.

The RUA adapter and pose policy run in separate Linux jobs. Runtime changes
also check the adapter. Changes to shared Cargo configuration or workflows
run both jobs. Native setup tests always use a freshly built UI on Linux,
macOS and Windows. Browser inputs, workflow changes, manual runs and releases
also run browser lint, dependency checks and the Chromium tests. Only
superseded pull-request runs are cancelled.

## Release the setup CLI

Update the version in `setup/native/Cargo.toml` and its lockfile. Update the
Rust and TypeScript install examples in `README.md` to use the same tag.
Push the matching tag after merging. The release workflow builds archives for
Linux, macOS and Windows with the bundled UI. A manual workflow run retains
archives without publishing. Reruns preserve existing release assets.

## Code Quality

```bash
lychee --offline README.md CONTRIBUTING.md runtime/README.md setup/README.md setup/COORDINATES.md
```

### TypeScript

```bash
pnpm lint       # Biome linting
pnpm typecheck  # TypeScript type checking
pnpm check      # Run all checks
```

Browser regression tests use Chromium and a simulated calibration service:

```sh
pnpm --dir setup/web exec playwright install chromium
pnpm --dir setup/web test
```

The test command builds the viewer and checks it in the browser without connecting
to physical hardware.

### Rust

```bash
cargo install cargo-machete --version 0.10.1 --locked
cargo install cargo-deny --version 0.22.3 --locked
cargo machete --with-metadata --skip-target-dir runtime
cargo deny --manifest-path runtime/Cargo.toml --config runtime/deny.toml --all-features --exclude-dev --locked check bans
cargo clippy --manifest-path runtime/Cargo.toml --all-targets --all-features -- -D warnings
cargo fmt --manifest-path runtime/Cargo.toml
cargo clippy --manifest-path setup/native/Cargo.toml --all-targets --all-features -- -D warnings
cargo fmt --manifest-path setup/native/Cargo.toml
```

## Code Style & Philosophy

### Typing & Pattern Matching

- Prefer **explicit types** over raw dicts -- make invalid states unrepresentable where practical
- Prefer **typed variants over string literals** when the set of valid values is known
- Use **exhaustive pattern matching** (`match` in Python and Rust, `ts-pattern` in TypeScript) so the type checker can verify all cases are handled
- Structure types to enable exhaustive matching when handling variants
- Prefer **shared internal functions over factory patterns** when extracting common logic from hooks or functions -- keep each export explicitly defined for better IDE navigation and readability

### Forward Compatibility

- **Unknown values**: Parse to an explicit `Unknown*` variant (never `None`), log at warn level, preserve raw data, gracefully ignore instead of raising exception

### Self-Documenting Code

- **Verbose naming**: Variable and function naming should read like documentation
- **Strategic comments**: Only for non-obvious logic or architectural decisions; avoid restating what code shows
