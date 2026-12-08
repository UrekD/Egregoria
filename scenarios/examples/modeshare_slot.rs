//! Mode-share report of a saved slot (MS-G): the regenerated Lesce slot, or any other.
//!
//! cargo run --release -p scenarios --example modeshare_slot -- <save-root> <slot> [hours] [label]
//!
//! Prints one summary line and, when `EGR_MODESHARE_DIR` is set, writes
//! `baseline-<label>.json` there. `hours` defaults to 30 game hours and the label to the slot.

use std::path::PathBuf;

fn main() -> Result<(), String> {
    let mut args = std::env::args().skip(1);
    let root = PathBuf::from(args.next().ok_or("missing <save-root>")?);
    let slot = args.next().ok_or("missing <slot>")?;
    let hours = match args.next() {
        Some(hours) => hours.parse().map_err(|_| format!("bad hours {hours:?}"))?,
        None => 30,
    };
    let label = args.next().unwrap_or_else(|| slot.clone());
    scenarios::builtin::modeshare::run_slot(&root, &slot, &label, hours).map(|_| ())
}
