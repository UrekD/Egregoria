//! INFILL-1: the render-side wet-cell scan. `Environment::is_water` is private and needs the
//! heightmap, so only the simulation can evaluate it — this checks that `render_block_raster`
//! marks the cells a curb encloses that sit in water, and leaves dry interior cells free.

use crate::map::blocks::BlockIndex;
use crate::map::infill::voids::Cell;
use crate::map::{LanePatternBuilder, RoadSegmentKind};
use crate::Simulation;
use geom::{vec2, vec3, Shape, Vec2, AABB};

#[test]
fn block_raster_marks_wet_cells_inside_the_curb() {
    super::init_test_simulation();
    let mut sim = Simulation::new_authored_flat(2, 0).unwrap();
    // A square block of pitch 176 around (544, 288) — its face raster stays under the
    // RASTER_MAX_CELLS cap — with the lake (512..576, 256..320) inside its curb.
    {
        let mut map = sim.map_mut();
        let pattern = LanePatternBuilder::default().build();
        let c = |dx: f32, dy: f32| vec3(544.0 + dx * 176.0, 288.0 + dy * 176.0, 0.0);
        let corners = [
            map.add_intersection(c(-0.5, -0.5)),
            map.add_intersection(c(0.5, -0.5)),
            map.add_intersection(c(0.5, 0.5)),
            map.add_intersection(c(-0.5, 0.5)),
        ];
        let roads = [
            map.connect(corners[0], corners[1], &pattern, RoadSegmentKind::Straight)
                .unwrap(),
            map.connect(corners[1], corners[2], &pattern, RoadSegmentKind::Straight)
                .unwrap(),
            map.connect(corners[2], corners[3], &pattern, RoadSegmentKind::Straight)
                .unwrap(),
            map.connect(corners[3], corners[0], &pattern, RoadSegmentKind::Straight)
                .unwrap(),
        ];
        map.finalize_import(&corners, &roads);
    }
    sim.edit_water(crate::map::WaterEdit::FillLake {
        basin: crate::map::WaterBasin::new(&[
            vec2(512.0, 256.0),
            vec2(576.0, 256.0),
            vec2(576.0, 320.0),
            vec2(512.0, 320.0),
        ])
        .unwrap(),
        level_dm: 0,
        depth_m: 5.0,
    })
    .unwrap();

    let map = sim.map();
    let index = BlockIndex::rebuild(&map);
    let block = index
        .blocks()
        .find(|(_, b)| b.aabb.contains(vec2(544.0, 288.0)))
        .map(|(_, b)| b.clone())
        .unwrap();
    let rendered = map.render_snapshot().render_block_raster(&block).unwrap();

    let lake = AABB::new_ll_ur(vec2(512.0, 256.0), vec2(576.0, 320.0));
    // Intersections of the fixture, to keep probes clear of the corner decks.
    let inter_pts: Vec<Vec2> = map
        .intersections()
        .values()
        .map(|inter| inter.pos.xy())
        .collect();

    let mut wet = 0;
    let mut dry_checked = 0;
    for j in 0..rendered.raster.h as i32 {
        for i in 0..rendered.raster.w as i32 {
            let p = rendered.raster.center(i, j);
            if !block.curb.contains(p) {
                continue;
            }
            let cell = rendered.raster.get(i, j);
            if lake.contains(p) {
                assert_eq!(
                    cell,
                    Cell::Occupied,
                    "lake cell at {p:?} must be marked wet"
                );
                wet += 1;
            } else if lake.expand(1.5).contains(p) {
                // Water edge band: skipped, the flood may bleed past the basin polygon.
            } else if map
                .lots
                .values()
                .any(|lot| lot.shape.bbox().expand(1.0).contains(p))
            {
                // Frontage lots: marked regardless (checked by the map::map::tests fixture).
            } else if inter_pts.iter().any(|q| (p - *q).mag2() < 25.0 * 25.0) {
                // Corner decks: not exercised here.
            } else {
                assert_eq!(
                    cell,
                    Cell::Free,
                    "dry interior cell at {p:?} must stay free"
                );
                dry_checked += 1;
            }
        }
    }
    assert!(
        wet > 40 * 40,
        "the whole lake inside the curb must be marked, got {wet} cells"
    );
    assert!(
        dry_checked > 100,
        "the scan must leave dry interior cells free"
    );
}
