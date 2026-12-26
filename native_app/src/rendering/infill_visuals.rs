//! INFILL-2 (stage 2, first consumer): placeholder visuals for the renderer-side infill
//! rasters. The decoration meshes are not in this stage, so every rebuilt block face gets a
//! flat-colour quad over its raster extent (the design's placeholder rule, §10 task 2). The
//! quad set is a map keyed by face: no duplicates, and evicted faces (deletions included) lose
//! their quad — no stragglers.

use std::collections::BTreeMap;

use geom::{Color, LinearColor, Polygon, Vec2};
use simulation::map::blocks::BlockKey;
use simulation::map::infill::source::InfillDelta;
use simulation::map::infill::voids::Raster;

use crate::rendering::immediate::ImmediateDraw;

/// Flat colour of the placeholder quads: a muted teal, distinct from every zone hue and from
/// the building placeholder shells (placeholder_color.rs keeps those out of zone hues too).
const INFILL_PLACEHOLDER_HEX: u64 = 0x2E6B5E;

/// Just above the ground pass, below props and the ground overlay: placeholders must never
/// fight the map meshes for the eye.
const QUAD_Z: f32 = 0.15;

#[derive(Default)]
pub struct InfillVisuals {
    /// World bounding boxes of the placeholder quads, one per live face raster.
    quads: BTreeMap<BlockKey, (Vec2, Vec2)>,
}

impl InfillVisuals {
    /// Folds one refresh's delta into the visual set: rebuilt faces get their quad, evicted
    /// faces lose theirs. A full refresh (or an overflowed journal) restarts the set.
    pub fn apply_delta(&mut self, delta: &InfillDelta) {
        if delta.full {
            self.quads.clear();
        }
        for key in &delta.invalidated {
            self.quads.remove(key);
        }
        for (key, raster) in &delta.rebuilt {
            if let Some(extent) = raster_extent(&raster.raster) {
                self.quads.insert(*key, extent);
            }
        }
    }

    /// Emits the placeholder quads as immediate orders for the current frame.
    pub fn draw(&self, draw: &mut ImmediateDraw) {
        let color: LinearColor = Color::from_hex(INFILL_PLACEHOLDER_HEX).into();
        for &(ll, ur) in self.quads.values() {
            let center = (ll + ur) * 0.5;
            let mut builder = draw.polygon(
                Polygon::centered_rect(center, (ur.x - ll.x).max(0.0), (ur.y - ll.y).max(0.0)),
                QUAD_Z,
            );
            builder.color(color);
        }
    }

    /// The live quad count (diagnostics and tests).
    pub fn len(&self) -> usize {
        self.quads.len()
    }
}

/// The world bounding box of a raster's cells: each cell spans ±0.5 m around its centre, and
/// [`Raster::covering_bounded`] renders block faces in the world-axis frame, so the corner
/// cells' centres grown by half a cell are exact.
fn raster_extent(raster: &Raster) -> Option<(Vec2, Vec2)> {
    let w = i32::try_from(raster.w).ok()?;
    let h = i32::try_from(raster.h).ok()?;
    if w == 0 || h == 0 {
        return None;
    }
    let c0 = raster.center(0, 0);
    let c1 = raster.center(w - 1, h - 1);
    Some((
        Vec2::new(c0.x.min(c1.x) - 0.5, c0.y.min(c1.y) - 0.5),
        Vec2::new(c0.x.max(c1.x) + 0.5, c0.y.max(c1.y) + 0.5),
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use simulation::map::infill::voids::{Cell, Frame};
    use simulation::map::BlockRaster;

    fn key(n: u64) -> BlockKey {
        BlockKey(simulation::map::blocks::HalfEdge {
            road: simulation::map::RoadID::from(slotmapd::KeyData::from_ffi(n)),
            forward: false,
        })
    }

    fn raster_at(x: f32, y: f32) -> BlockRaster {
        BlockRaster {
            raster: Raster::new(Frame::new(Vec2::X), (x as i32, y as i32), 4, 6, Cell::Free),
            curb_runs: Vec::new(),
            trees: Vec::new(),
        }
    }

    #[test]
    fn infill_visuals_track_rebuilds_and_evictions() {
        let mut visuals = InfillVisuals::default();
        let delta = InfillDelta {
            full: false,
            invalidated: [key(1)].into_iter().collect(),
            rebuilt: vec![(key(2), raster_at(10.0, 20.0))],
        };
        visuals.apply_delta(&delta);
        assert_eq!(visuals.len(), 1, "rebuilt faces get a quad, evicted ones none");

        // Rebuilding the same face replaces its quad: no duplicates.
        let delta = InfillDelta {
            full: false,
            invalidated: Default::default(),
            rebuilt: vec![(key(2), raster_at(30.0, 40.0))],
        };
        visuals.apply_delta(&delta);
        assert_eq!(visuals.len(), 1);
        let (ll, ur) = visuals.quads[&key(2)];
        assert_eq!(ll, Vec2::new(30.0, 40.0), "the extent follows the new raster");
        assert_eq!(ur, Vec2::new(34.0, 46.0));

        // A deletion evicts without rebuilding.
        let delta = InfillDelta {
            full: false,
            invalidated: [key(2)].into_iter().collect(),
            rebuilt: Vec::new(),
        };
        visuals.apply_delta(&delta);
        assert_eq!(visuals.len(), 0, "evicted faces lose their quad");

        // A full refresh restarts the set.
        visuals.apply_delta(&InfillDelta {
            full: true,
            ..Default::default()
        });
        assert_eq!(visuals.len(), 0);
    }
}