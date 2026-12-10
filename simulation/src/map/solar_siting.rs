use super::{Building, BuildingID, LaneKind, Map, ProjectFilter, ProjectKind, Road, RoadID, Zone};
use crate::world_command::Rejection;
use geom::{Intersect, Polygon, Segment, Shape, Vec2, OBB};
use ordered_float::OrderedFloat;
use prototypes::BuildingGen;

impl Map {
    /// Rank driving roads by edge distance to the farm and check access from its door.
    pub fn solar_access_road(
        &self,
        footprint: &OBB,
        zone: &Zone,
        gen: BuildingGen,
    ) -> Option<RoadID> {
        zone.validated_area()?;
        let reach = solar_road_reach(&zone.poly);
        let roads = self
            .spatial_map()
            .query(zone.poly.bbox().expand(reach), ProjectFilter::ROAD)
            .filter_map(|project| {
                let ProjectKind::Road(id) = project else {
                    return None;
                };
                let distance = solar_frontage_distance(&zone.poly, self.get(id)?)?;
                (distance <= reach).then_some((OrderedFloat(distance), id))
            });
        if !self.land_ownership().is_tiled() {
            return roads.min().map(|(_, id)| id);
        }
        let mut roads: Vec<_> = roads.collect();
        roads.sort_unstable();
        let door = Building::door_position(footprint, gen, self.environment()).xy();
        roads
            .into_iter()
            .map(|(_, id)| id)
            .find(|&id| self.authorize_site_access(id, door, None, None).is_ok())
    }

    pub(crate) fn validate_solar_placement(
        &self,
        footprint: &OBB,
        zone: Option<&Zone>,
        road: Option<RoadID>,
    ) -> Result<(), Rejection> {
        let zone = zone.ok_or(Rejection::InvalidZone)?;
        self.validate_solar_zone(zone, footprint.center(), None)?;
        if zone.poly.as_slice() != footprint.corners {
            let bounds = self.environment().bounds();
            if !footprint
                .corners
                .iter()
                .all(|&point| bounds.contains(point))
            {
                return Err(Rejection::InvalidBuilding);
            }
            self.validate_solar_clearance(&Polygon(footprint.corners.to_vec()), None)?;
        }
        let distance = road
            .and_then(|id| self.get(id))
            .and_then(|road| solar_frontage_distance(&zone.poly, road));
        if distance.is_some_and(|distance| distance <= solar_road_reach(&zone.poly)) {
            Ok(())
        } else {
            Err(Rejection::InvalidConnection)
        }
    }

    pub(super) fn validate_solar_zone(
        &self,
        zone: &Zone,
        anchor: Vec2,
        building: Option<BuildingID>,
    ) -> Result<(), Rejection> {
        let bounds = self.environment().bounds();
        if zone.poly.len() > 256
            || !zone.poly.iter().all(|&point| bounds.contains(point))
            || !zone.has_simple_boundary()
            || !zone.poly.contains(anchor)
            || zone.poly.distance(anchor) <= 0.001
        {
            return Err(Rejection::InvalidZone);
        }
        self.validate_solar_clearance(&zone.poly, building)
    }

    fn validate_solar_clearance(
        &self,
        footprint: &Polygon,
        building: Option<BuildingID>,
    ) -> Result<(), Rejection> {
        let spatial = self.spatial_map();
        if spatial
            .query(footprint, ProjectFilter::ROAD | ProjectFilter::INTER)
            .next()
            .is_some()
        {
            return Err(Rejection::RoadOverlap);
        }
        for id in spatial.building_candidates(footprint.bbox()) {
            if Some(id) == building {
                continue;
            }
            let other = &self.buildings()[id];
            if other
                .physical_obb()
                .is_some_and(|obb| footprint.intersects(obb))
                || other.zone.as_ref().is_some_and(|zone| {
                    footprint.intersects(&zone.poly)
                        || footprint
                            .segments()
                            .any(|edge| zone.poly.segments().any(|other| edge.intersects(&other)))
                })
            {
                return Err(Rejection::BuildingOverlap);
            }
        }
        Ok(())
    }
}

fn solar_road_reach(footprint: &Polygon) -> f32 {
    footprint.bbox().size().mag() * 0.5 + 24.0
}

fn solar_frontage_distance(footprint: &Polygon, road: &Road) -> Option<f32> {
    if !road.lanes_iter().any(|(_, kind)| kind == LaneKind::Driving) {
        return None;
    }
    let points = road.interfaced_points();
    if footprint.contains(points.first().xy()) {
        return Some(0.0);
    }
    let distance = points
        .segments()
        .flat_map(|segment| {
            let segment = Segment::new(segment.src.xy(), segment.dst.xy());
            footprint
                .segments()
                .map(move |edge| edge.distance(&segment))
        })
        .reduce(f32::min)?;
    Some((distance - road.width * 0.5).max(0.0))
}
