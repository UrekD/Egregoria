# Lesce Town traffic fixture

`p7_current_lesce_release.json` pins the wet opening from the source commit
recorded in its fingerprint. The ZIP, metadata and build report in
`p7_current_lesce/` belong together. A fresh generation has a different
snapshot revision and publication time.

Run the following from the repository root with the producer commit
available in Git history. The staging directory must be new.

```sh
cargo run --locked --release -p scenarios -- traffic-repair stage \
  --class release --manifest scenarios/tests/fixtures/p7_current_lesce_release.json \
  --bundle-root scenarios/tests/fixtures/p7_current_lesce --out target/lesce-stage
```

To capture a separate fixture for a future release, run `make citymap-gate`
on the committed candidate, then run the recorder on its verified slot files.
Keep the resulting schedule, manifest and matching town files together.
Preserve existing pins, including the archived `p7_wet_lesce_release.json`.

```sh
EGR_TOWN_ROOT="${CARGO_TARGET_DIR:-target}/release-slots/current/slots" \
EGR_PACK_OUT="${CARGO_TARGET_DIR:-target}/new-lesce-pack" \
cargo test --locked --release -p scenarios --lib record_current_wet_lesce_pack -- --ignored
```
