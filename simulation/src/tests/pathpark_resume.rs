//! A resumed city keeps the lane-graph revision its driveway state is stamped with.

use super::TestCtx;
use crate::map::{LanePatternBuilder, MapProject, ProjectKind, RoadSide};
use crate::transportation::DrivewayPortal;
use crate::Simulation;
use common::saveload::{Bincode, Encoder};
use geom::vec3;

/// The lane-graph revision is a counter of edits since the city was built. A save with no
/// driveway or pending property search used to omit it, so the resumed city counted from
/// zero and wrote different driveway and property-parking state from the uninterrupted one
/// whenever a facility or search appeared later.
#[test]
fn pathpark_resume_keeps_the_lane_graph_revision_of_an_idle_save() {
    let mut ctx = TestCtx::new();
    let road = {
        let mut map = ctx.g.map_mut();
        let pattern = LanePatternBuilder::default().parking(false).build();
        let mut joint = ProjectKind::Ground;
        let mut last = None;
        for i in 0..4 {
            let point = |i: usize| vec3(40. + 88. * i as f32, 350., 0.);
            let from = map
                .resolve_connection_endpoint(MapProject {
                    pos: point(i),
                    kind: joint,
                })
                .unwrap();
            let to = map
                .resolve_connection_endpoint(MapProject::ground(point(i + 1)))
                .unwrap();
            let made = map.connect_projects(from, to, None, &pattern);
            joint = ProjectKind::Intersection(made.dst);
            last.get_or_insert(made.road);
        }
        last.unwrap()
    };
    assert!(
        ctx.g.map().directed_route_revision().0 > 0,
        "building the roads must have advanced the revision"
    );
    for _ in 0..8 {
        ctx.tick_fast();
    }

    let mut resumed: Simulation = Bincode::decode(&Bincode::encode(&ctx.g).unwrap()).unwrap();
    assert_eq!(
        resumed.map().directed_route_revision(),
        ctx.g.map().directed_route_revision()
    );
    assert_eq!(resumed.hashes(), ctx.g.hashes());

    for sim in [&mut ctx.g, &mut resumed] {
        let anchor = sim.map().pick_curb(road, RoadSide::Right, 4_500).unwrap();
        DrivewayPortal::place(sim, anchor).unwrap();
    }
    assert_eq!(resumed.hashes(), ctx.g.hashes());
}
