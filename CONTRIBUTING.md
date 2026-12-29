# Contributing

## Development

Requires Rust **1.83** or newer (MSRV `1.83`, per `Cargo.toml`).

```sh
cargo fmt --check
cargo clippy --workspace --all-targets
cargo test --workspace
cargo publish --dry-run -p vioarm-core
```

Workspace automation (such as fetching/verifying CMSIS packs) runs via `cargo xtask` (e.g., `cargo xtask packs --verify`).

The differential conformance suite (`vioarm-qemu`) needs `qemu-system-arm` on `PATH` (validated oracle versions: `10.2.1`, `8.2.2`, and `7.2.22`); clang-compiled firmware tests need `clang`/`llvm-objcopy`.

## Pull requests

- Keep `cargo fmt --check` clean (CI enforces).
- Add a `CHANGELOG.md` entry under `Unreleased`.
- Regenerate SVD tables with `cargo run -p vioarm-svd -- <svd> <out>` and do not hand-edit `vioarm-svd-tables/src/*.rs`.

## Reporting issues

Use the issue templates in `.github/ISSUE_TEMPLATE/`.
