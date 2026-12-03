use geom::{vec2, BaseNode, Polygon, Shape, Vec2, Vec3, AABB, OBB};
use itertools::Either;
use prototypes::BuildingGen;

use super::{
    base_node_support, Building, BuildingID, IntersectionID, LandDenial, LandTileId, LotID, Map,
    ProjectFilter, ProjectKind, Road, RoadID, Zone,
};

pub(crate) enum PreparedEffects<'a> {
    Point(Vec2),
    Footprint(&'a [Vec2]),
    BaseNode(BaseNode),
    Road(RoadID),
    Junction(IntersectionID),
    Building(BuildingID),
    Lot(LotID),
}

impl Map {
    /// Land authority for resolved effects. Environmental and price checks remain
    /// in the callers' existing planners.
    pub(crate) fn authorize_land_effects(
        &self,
        effects: PreparedEffects<'_>,
    ) -> Result<(), LandDenial> {
        if !self.land_ownership().is_tiled() {
            return Ok(());
        }
        use PreparedEffects::*;
        match effects {
            Point(point) => self.authorize_land_point(point, None),
            Footprint(points) => self.authorize_land_footprint(points, None),
            BaseNode(node) => {
                let bounds = base_node_support(node, self);
                self.authorize_land_footprint(&rect_corners(bounds), None)
            }
            Road(id) => {
                self.mutable_object(id.into())?;
                let road = self.get(id).ok_or(LandDenial::RequiresMutableAccess)?;
                for triangle in super::land_deck_triangles(road) {
                    self.authorize_land_effects(Footprint(&triangle.map(Vec3::xy)))?;
                }
                Ok(())
            }
            Junction(id) => {
                self.mutable_object(id.into())?;
                let inter = self.get(id).ok_or(LandDenial::RequiresMutableAccess)?;
                self.land_ownership().check_point(inter.pos.xy())
            }
            Building(id) => {
                self.mutable_object(id.into())?;
                let b = self.get(id).ok_or(LandDenial::RequiresMutableAccess)?;
                self.authorize_site(
                    &b.obb,
                    b.zone.as_ref(),
                    b.connected_road,
                    b.door_pos.xy(),
                    None,
                )
            }
            Lot(id) => {
                let lot = self.get(id).ok_or(LandDenial::RequiresMutableAccess)?;
                self.authorize_frontage(lot.parent, &lot.shape, None)
            }
        }
    }

    pub(super) fn mutable_object(&self, object: ProjectKind) -> Result<(), LandDenial> {
        if self.land_ownership().is_protected(object) {
            return Err(LandDenial::ProtectedGateway);
        }
        Ok(())
    }

    fn authorize_land_point(&self, point: Vec2, work: Option<&mut usize>) -> Result<(), LandDenial> {
        let land = self.land_ownership();
        if !land.is_tiled() {
            return Ok(());
        }
        land.check_point(point)?;
        if self
            .spatial_map
            .protected_at_point(point, land, work)
            .map_err(|_| LandDenial::WorkLimit)?
        {
            return Err(LandDenial::ProtectedGateway);
        }
        Ok(())
    }

    pub(super) fn authorize_land_footprint(
        &self,
        points: &[Vec2],
        purchased: Option<LandTileId>,
    ) -> Result<(), LandDenial> {
        self.authorize_land_footprint_with_deck(points, purchased, None, None)
    }

    pub(super) fn authorize_surface_footprint(
        &self,
        points: &[Vec2],
        work: &mut usize,
    ) -> Result<(), LandDenial> {
        self.authorize_land_footprint_with_deck(points, None, None, Some(work))
    }

    pub(super) fn authorize_existing_road_deck(&self, id: RoadID) -> Result<(), LandDenial> {
        self.mutable_object(id.into())?;
        let road = self.get(id).ok_or(LandDenial::RequiresMutableAccess)?;
        // The existing road already joins these junctions. Its deck and the
        // shared junction outline can overlap at the trimmed interface.
        for triangle in super::land_deck_triangles(road) {
            self.authorize_existing_road_triangle(road, triangle)?;
        }
        Ok(())
    }

    pub(super) fn authorize_existing_road_triangle(
        &self,
        live: &Road,
        triangle: [Vec3; 3],
    ) -> Result<(), LandDenial> {
        self.authorize_land_footprint_with_deck(
            &triangle.map(Vec3::xy),
            None,
            Some((live, triangle)),
            None,
        )
    }

    fn authorize_land_footprint_with_deck(
        &self,
        points: &[Vec2],
        purchased: Option<LandTileId>,
        deck: Option<(&Road, [Vec3; 3])>,
        mut work: Option<&mut usize>,
    ) -> Result<(), LandDenial> {
        let spend = |work: &mut usize, units| {
            super::spend_water_work(work, units).map_err(|_| LandDenial::WorkLimit)
        };
        let bounds = Polygon::from(points).bbox();
        if let Some(work) = work.as_deref_mut() {
            let tiles = (bounds.ur - bounds.ll) / super::LAND_TILE_SIZE;
            spend(
                work,
                (tiles.x.ceil() as usize + 2)
                    .saturating_mul(tiles.y.ceil() as usize + 2)
                    .saturating_mul(points.len()),
            )?;
        }
        self.land_ownership().check_polygon(points, purchased)?;
        if let Some(work) = work.as_deref_mut() {
            self.spatial_map
                .reserve_construction_query(bounds, work)
                .map_err(|_| LandDenial::WorkLimit)?;
        }
        let candidates = self
            .spatial_map
            .construction_candidates(
                bounds,
                ProjectFilter::ROAD | ProjectFilter::INTER | ProjectFilter::BUILDING,
            )
            .filter(|&object| self.land_ownership().is_protected(object));
        // A hit ends the scan, so metered geometry needs a stable order across reloads.
        let candidates = if work.is_some() {
            let mut candidates: Vec<_> = candidates.collect();
            candidates.sort_unstable();
            Either::Left(candidates.into_iter())
        } else {
            Either::Right(candidates)
        };
        for object in candidates {
            let overlaps = match object {
                ProjectKind::Road(id) => {
                    let road = &self.roads[id];
                    if let Some(work) = work.as_deref_mut() {
                        spend(work, 32 * road.interfaced_points().len())?;
                    }
                    let shared = deck.and_then(|(deck_road, _)| {
                        [deck_road.src, deck_road.dst]
                            .into_iter()
                            .find(|end| [road.src, road.dst].contains(end))
                            .map(|end| {
                                let radius =
                                    road.interface_from(end).max(deck_road.interface_from(end))
                                        + (road.width + deck_road.width) * 0.5;
                                (self.intersections[end].pos.xy(), radius * radius)
                            })
                    });
                    let at_interface = |triangle: [Vec3; 3]| {
                        shared.is_some_and(|(center, radius_squared)| {
                            triangle
                                .iter()
                                .all(|p| p.xy().distance2(center) <= radius_squared)
                        })
                    };
                    super::land_deck_triangles(road).any(|triangle| {
                        !deck.is_some_and(|(_, existing)| {
                            at_interface(existing)
                                || at_interface(triangle)
                                || decks_separated(height_range(existing), height_range(triangle))
                        }) && polygons_overlap(points, &triangle.map(Vec3::xy))
                    })
                }
                ProjectKind::Intersection(id) => {
                    if deck.is_some_and(|(road, _)| id == road.src || id == road.dst) {
                        continue;
                    }
                    let outline = match work.as_deref_mut() {
                        Some(work) => self.land_junction_outline_with_work(id, work),
                        None => self.land_junction_outline(id),
                    }
                    .map_err(|_| LandDenial::WorkLimit)?;
                    if let Some(work) = work.as_deref_mut() {
                        spend(work, outline.len().saturating_add(4).saturating_pow(2))?;
                    }
                    polygons_overlap(points, outline.as_slice())
                }
                ProjectKind::Building(id) => {
                    let building = &self.buildings[id];
                    if let Some(work) = work.as_deref_mut() {
                        let vertices = building.zone.as_ref().map_or(0, |zone| zone.poly.len());
                        spend(work, vertices.saturating_add(8).saturating_pow(2))?;
                    }
                    polygons_overlap(points, &building.obb.corners)
                        || building
                            .zone
                            .as_ref()
                            .is_some_and(|zone| polygons_overlap(points, zone.poly.as_slice()))
                }
                _ => unreachable!("a protected root is a road, junction, or building"),
            };
            if overlaps {
                return Err(LandDenial::ProtectedGateway);
            }
        }
        Ok(())
    }

    pub(super) fn authorize_site(
        &self,
        shape: &OBB,
        zone: Option<&Zone>,
        access: Option<RoadID>,
        door: Vec2,
        purchased: Option<LandTileId>,
    ) -> Result<(), LandDenial> {
        if !self.land_ownership().is_tiled() {
            return Ok(());
        }
        self.authorize_land_footprint(&shape.corners, purchased)?;
        if let Some(zone) = zone {
            self.authorize_zone_polygon(zone)?;
        }
        if purchased.is_none() {
            self.authorize_land_effects(PreparedEffects::Point(door))?;
        }
        if let Some(road) = access {
            self.mutable_object(road.into())?;
            let road = self.get(road).ok_or(LandDenial::RequiresMutableAccess)?;
            let street = road.points().project_2d(door).xy();
            self.authorize_connector(door, street, 1.5, purchased)?;
        }
        Ok(())
    }

    pub(super) fn authorize_connector(
        &self,
        from: Vec2,
        to: Vec2,
        radius: f32,
        purchased: Option<LandTileId>,
    ) -> Result<(), LandDenial> {
        self.authorize_connector_with_work(from, to, radius, purchased, None)
    }

    fn authorize_connector_with_work(
        &self,
        from: Vec2,
        to: Vec2,
        radius: f32,
        purchased: Option<LandTileId>,
        work: Option<&mut usize>,
    ) -> Result<(), LandDenial> {
        let segment = to - from;
        let Some(axis) = segment.try_normalize() else {
            return self.authorize_land_point(from, work);
        };
        let path = OBB::new((from + to) * 0.5, axis, segment.mag(), radius * 2.0);
        self.authorize_land_footprint_with_deck(&path.corners, purchased, None, work)
    }

    pub(in crate::map) fn authorize_frontage(
        &self,
        road: RoadID,
        shape: &OBB,
        purchased: Option<LandTileId>,
    ) -> Result<(), LandDenial> {
        let front = (shape.corners[0] + shape.corners[1]) * 0.5;
        self.authorize_site(shape, None, Some(road), front, purchased)
    }

    fn authorize_zone_polygon(&self, zone: &Zone) -> Result<(), LandDenial> {
        let points = zone.poly.as_slice();
        if points.len() > 256 {
            return Err(LandDenial::WorkLimit);
        }
        if points.len() < 3 || points.iter().any(|point| !point.is_finite()) {
            return Err(LandDenial::OutsideMap);
        }
        use geom::Intersect;
        let edges: Vec<_> = zone.poly.segments().collect();
        for (i, edge) in edges.iter().enumerate() {
            if edge.src == edge.dst
                || edges
                    .iter()
                    .enumerate()
                    .skip(i + 2)
                    .any(|(j, other)| (i != 0 || j + 1 != edges.len()) && edge.intersects(other))
            {
                return Err(LandDenial::OutsideMap);
            }
        }
        self.authorize_land_effects(PreparedEffects::Footprint(points))
    }

    pub(crate) fn authorize_new_building(
        &self,
        shape: &OBB,
        gen: BuildingGen,
        zone: Option<&Zone>,
        road: Option<RoadID>,
    ) -> Result<(), LandDenial> {
        if !self.land_ownership().is_tiled() {
            return Ok(());
        }
        let door = Building::door_position(shape, gen, self.environment());
        self.authorize_site(shape, zone, road, door.xy(), None)?;
        if let Some(zone) = zone {
            self.authorize_displaced_lots(zone.poly.clone())?;
        } else {
            self.authorize_displaced_lots(*shape)?;
        }
        Ok(())
    }

    pub(crate) fn authorize_zone_change(
        &self,
        id: BuildingID,
        zone: &Zone,
    ) -> Result<(), LandDenial> {
        self.authorize_land_effects(PreparedEffects::Building(id))?;
        if self.land_ownership().is_tiled() {
            self.authorize_zone_polygon(zone)?;
            self.authorize_displaced_lots(zone.poly.clone())?;
        }
        Ok(())
    }

    pub(super) fn authorize_displaced_lots(
        &self,
        shape: impl geom::Intersect<geom::ShapeEnum> + geom::Intersect<AABB> + Clone,
    ) -> Result<(), LandDenial> {
        if self.land_ownership().is_tiled() {
            for object in self.spatial_map.query(shape, ProjectFilter::LOT) {
                if let ProjectKind::Lot(id) = object {
                    self.authorize_land_effects(PreparedEffects::Lot(id))?;
                }
            }
        }
        Ok(())
    }

    pub(crate) fn authorize_player_train(
        &self,
        wagons: &[prototypes::RollingStockID],
        lane: &super::Lane,
        nose: f32,
    ) -> Result<(), crate::world_command::Rejection> {
        use crate::world_command::Rejection;
        if !self.land_ownership().is_tiled() {
            return Ok(());
        }
        self.mutable_object(lane.parent.into())?;
        let tail = nose - crate::transportation::train::train_length(wagons);
        if tail < 0.0 || nose > lane.points.length() || !tail.is_finite() {
            return Err(Rejection::InvalidTrain);
        }
        let mut previous = lane.points.point_along(tail).xy();
        let mut distance = 0.0;
        for segment in lane.points.segments() {
            distance += segment.src.distance(segment.dst);
            if distance <= tail {
                continue;
            }
            let next = if distance < nose {
                segment.dst
            } else {
                lane.points.point_along(nose)
            };
            self.authorize_connector(previous, next.xy(), 2.5, None)?;
            if distance >= nose {
                break;
            }
            previous = next.xy();
        }
        Ok(())
    }

    pub(crate) fn authorize_transit_site(
        &self,
        anchor: Vec3,
        walk: Vec3,
        berth: Vec3,
        axis: Vec2,
        road: RoadID,
    ) -> Result<(), LandDenial> {
        self.authorize_transit_site_with_work(anchor, walk, berth, axis, road, None)
    }

    pub(crate) fn authorize_transit_site_with_work(
        &self,
        anchor: Vec3,
        walk: Vec3,
        berth: Vec3,
        axis: Vec2,
        road: RoadID,
        mut work: Option<&mut usize>,
    ) -> Result<(), LandDenial> {
        if !self.land_ownership().is_tiled() {
            return Ok(());
        }
        self.mutable_object(road.into())?;
        self.authorize_land_point(anchor.xy(), work.as_deref_mut())?;
        self.authorize_connector_with_work(walk.xy(), berth.xy(), 1.5, None, work.as_deref_mut())?;
        let footprint = OBB::new(berth.xy(), axis, 30.0, 4.0);
        self.authorize_land_footprint_with_deck(&footprint.corners, None, None, work)
    }
}

fn height_range(points: [Vec3; 3]) -> (f32, f32) {
    let [a, b, c] = points.map(|point| point.z);
    (a.min(b).min(c), a.max(b).max(c))
}

fn decks_separated((min_a, max_a): (f32, f32), (min_b, max_b): (f32, f32)) -> bool {
    // Commissioned corridors may have a grade-separated street beneath them.
    // Use a conservative clearance over both entire triangles.
    min_a - max_b >= 6.5 || min_b - max_a >= 6.5
}

pub(super) fn rect_corners(bounds: AABB) -> [Vec2; 4] {
    [
        bounds.ll,
        vec2(bounds.ur.x, bounds.ll.y),
        bounds.ur,
        vec2(bounds.ll.x, bounds.ur.y),
    ]
}

// A proper boundary crossing or an interior vertex proves positive-area
// overlap. Collinear boundaries also overlap when their interiors face the
// same side. A shared edge with interiors on opposite sides is just contact.
fn polygons_overlap(a: &[Vec2], b: &[Vec2]) -> bool {
    use geom::Vec2d;
    let point = |p: Vec2| Vec2d::new(f64::from(p.x), f64::from(p.y));
    let edges = |points: &[Vec2]| {
        (0..points.len())
            .map(|i| (points[i], points[(i + 1) % points.len()]))
            .collect::<Vec<_>>()
    };
    if a.len() < 3 || b.len() < 3 {
        return false;
    }
    let a_edges = edges(a);
    let b_edges = edges(b);
    let area = |edges: &[(Vec2, Vec2)]| {
        edges
            .iter()
            .map(|&(a, b)| point(a).perp_dot(point(b)))
            .sum::<f64>()
    };
    let a_area = area(&a_edges);
    let b_area = area(&b_edges);
    if a_area == 0.0 || b_area == 0.0 {
        return false;
    }
    let strictly_inside = |vertex: Vec2d, boundary: &[(Vec2, Vec2)]| {
        let mut inside = false;
        for &(start, end) in boundary {
            let (start, end) = (point(start), point(end));
            let along = end - start;
            let offset = vertex - start;
            let cross = along.perp_dot(offset);
            if cross == 0.0
                && along != Vec2d::ZERO
                && (0.0..=along.dot(along)).contains(&along.dot(offset))
            {
                return false;
            }
            if (start.y > vertex.y) != (end.y > vertex.y) && (cross > 0.0) == (along.y > 0.0) {
                inside = !inside;
            }
        }
        inside
    };
    if a.iter()
        .any(|&vertex| strictly_inside(point(vertex), &b_edges))
        || b.iter()
            .any(|&vertex| strictly_inside(point(vertex), &a_edges))
    {
        return true;
    }
    for &(a1, a2) in &a_edges {
        let a1 = point(a1);
        let da = point(a2) - a1;
        for &(b1, b2) in &b_edges {
            let b1 = point(b1);
            let b2 = point(b2);
            let db = b2 - b1;
            let ab1 = da.perp_dot(b1 - a1);
            let ab2 = da.perp_dot(b2 - a1);
            let ba1 = db.perp_dot(a1 - b1);
            let ba2 = db.perp_dot(a1 + da - b1);
            if ab1 * ab2 < 0.0 && ba1 * ba2 < 0.0 {
                return true;
            }
            if ab1 == 0.0 && ab2 == 0.0 && da.dot(db) * a_area * b_area > 0.0 {
                let c = da.dot(b1 - a1);
                let d = da.dot(b2 - a1);
                if c.max(d).min(da.dot(da)) > c.min(d).max(0.0) {
                    return true;
                }
            }
        }
    }
    // Proper crossings and interior vertices miss chords of an inscribed
    // polygon. Between consecutive boundary contacts, each open edge segment
    // lies on one side of the boundary (or lies along it).
    let has_interior_edge = |edges: &[(Vec2, Vec2)], boundary: &[(Vec2, Vec2)]| {
        edges.iter().any(|&(start, end)| {
            let (start, end) = (point(start), point(end));
            let direction = end - start;
            if direction == Vec2d::ZERO {
                return false;
            }
            let axis = |vertex: Vec2d| {
                if direction.x == 0.0 {
                    vertex.y
                } else {
                    vertex.x
                }
            };
            let edge_min = axis(start).min(axis(end));
            let edge_max = axis(start).max(axis(end));
            let mut contacts = vec![start, end];
            let mut shared_spans = Vec::new();
            for &(other_start, other_end) in boundary {
                let (other_start, other_end) = (point(other_start), point(other_end));
                if direction.perp_dot(other_start - start) != 0.0 {
                    continue;
                }
                let first = axis(other_start);
                if edge_min < first && first < edge_max {
                    contacts.push(other_start);
                }
                if direction.perp_dot(other_end - start) == 0.0 {
                    let second = axis(other_end);
                    let span_min = first.min(second).max(edge_min);
                    let span_max = first.max(second).min(edge_max);
                    if span_min < span_max {
                        shared_spans.push((span_min, span_max));
                    }
                }
            }
            contacts.sort_unstable_by(|a, b| axis(*a).total_cmp(&axis(*b)));
            contacts.windows(2).any(|range| {
                let (low, high) = (axis(range[0]), axis(range[1]));
                // Classify shared spans from the original endpoints. A reconstructed
                // midpoint can round off a sloped boundary.
                low < high
                    && !shared_spans.iter().any(|&(a, b)| a <= low && high <= b)
                    && strictly_inside((range[0] + range[1]) * 0.5, boundary)
            })
        })
    };
    has_interior_edge(&a_edges, &b_edges) || has_interior_edge(&b_edges, &a_edges)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scale_s3_protected_footprint_work_survives_reload() {
        use crate::map::{BuildingKind, GatewayRole, LandMode, ProtectedRoot};
        use crate::{MapPreset, NewGameOptions, Simulation};
        use common::saveload::{Bincode, Encoder};

        crate::tests::init_test_simulation();
        let sim = Simulation::new_game(&NewGameOptions {
            preset: MapPreset::Flat,
            terrain_chunks: 16,
            land_mode: LandMode::Tiled,
            ..NewGameOptions::default()
        })
        .unwrap();
        let loaded: Simulation = Bincode::decode(&Bincode::encode(&sim).unwrap()).unwrap();
        let map = sim.map();
        let loaded = loaded.map();
        let land = map.land_ownership();
        let rail = land
            .reserves()
            .find_map(|root| match root {
                ProtectedRoot::Road(GatewayRole::Rail, id) => Some(id),
                _ => None,
            })
            .unwrap();
        let station = map
            .buildings()
            .values()
            .find(|b| matches!(b.kind, BuildingKind::RailFreightStation(_)))
            .unwrap();
        let edge = vec2(station.obb.bbox().ur.x, station.obb.center().y);
        // The diagonal reaches the rail just beyond the station's east edge.
        let footprint = OBB::new(
            edge + vec2(11.5, 12.0),
            vec2(1.0, -1.0).normalize(),
            30.0,
            4.0,
        );
        assert!(!polygons_overlap(&footprint.corners, &station.obb.corners));
        for map in [&*map, &*loaded] {
            let mut candidates: Vec<_> = map
                .spatial_map
                .construction_candidates(
                    footprint.bbox(),
                    ProjectFilter::ROAD | ProjectFilter::BUILDING,
                )
                .filter(|&object| land.is_protected(object))
                .collect();
            candidates.sort_unstable();
            assert_eq!(candidates, [rail.into(), station.id.into()]);
        }

        let check = |map: &Map, mut work| {
            let result = map.authorize_surface_footprint(&footprint.corners, &mut work);
            (result, work)
        };
        let (result, remaining) = check(&map, usize::MAX);
        assert_eq!(result, Err(LandDenial::ProtectedGateway));
        let tight = usize::MAX - remaining;
        let allowances = [tight, tight + 1];
        assert_eq!(
            allowances.map(|work| check(&loaded, work)),
            allowances.map(|work| check(&map, work)),
        );
    }

    #[test]
    fn pathpark_wave3_dense_pad_authority_spends_raw_cell_work() {
        let mut map = Map::empty();
        let pad = OBB::new(vec2(125.0, 125.0), Vec2::X, 2.5, 2.5);
        let mut work = 256;
        assert!(map
            .authorize_surface_footprint(&pad.corners, &mut work)
            .is_ok());

        // The query returns no intersections. Their raw memberships still cost work.
        for i in 0..256 {
            map.add_intersection(vec2(101.0 + i as f32 / 128.0, 101.0).z0());
        }
        let mut work = 256;
        assert_eq!(
            map.authorize_surface_footprint(&pad.corners, &mut work),
            Err(LandDenial::WorkLimit)
        );
        assert_eq!(work, 0);
    }

    #[test]
    fn pathpark_fu_driveway_pad_authority_is_metered() {
        use crate::map::building_parking::DRIVEWAY_PAD_WORK;

        let mut map = Map::empty();
        let pad = OBB::new(vec2(125.0, 125.0), Vec2::X, 2.5, 2.5);
        let mut work = DRIVEWAY_PAD_WORK;
        assert_eq!(map.authorize_driveway_pad(&pad.corners, &mut work), Ok(()));
        assert!(work < DRIVEWAY_PAD_WORK);

        // Every pad of a layout in a crowded cell pays for the cell's raw
        // memberships, so the layout runs out of work and is refused.
        for i in 0..256 {
            map.add_intersection(vec2(101.0 + i as f32 / 128.0, 101.0).z0());
        }
        let mut work = DRIVEWAY_PAD_WORK;
        let mut authorized = 0;
        while map.authorize_driveway_pad(&pad.corners, &mut work).is_ok() {
            authorized += 1;
        }
        assert_eq!(
            map.authorize_driveway_pad(&pad.corners, &mut work),
            Err(LandDenial::WorkLimit)
        );
        assert_eq!(work, 0);
        assert!(authorized <= DRIVEWAY_PAD_WORK / 256);
    }

    #[test]
    fn tiles_fix_inscribed_reserve_overlap_and_boundary_contact() {
        let reserve = rect_corners(AABB::new_ll_ur(Vec2::ZERO, vec2(10.0, 10.0)));
        let inscribed = [vec2(5.0, 0.0), vec2(10.0, 5.0), vec2(0.0, 5.0)];
        let contact = [vec2(1.0, 0.0), vec2(5.0, -5.0), vec2(9.0, 0.0)];
        assert!(!polygons_overlap(&reserve, &contact));
        assert!(polygons_overlap(&reserve, &inscribed));
        assert!(polygons_overlap(&inscribed, &reserve));
    }

    #[test]
    fn tiles_fix_sloped_partial_edge_contact() {
        let a = [vec2(72.0, 43.0), vec2(69.0, 16.0), vec2(77.0, 43.0)];
        let b = [vec2(69.0, 16.0), vec2(70.0, 25.0), vec2(62.0, 16.0)];
        assert_eq!(
            [polygons_overlap(&a, &b), polygons_overlap(&b, &a)],
            [false; 2]
        );
    }
}
