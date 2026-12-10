use std::borrow::Cow;
use std::collections::{BTreeMap, BTreeSet};
use std::io;

use common::saveload::{Bincode, Encoder};
use geom::{Shape, Vec2};
use serde::{Deserialize, Serialize};
use slotmapd::Key;

use crate::map::{
    BuildingID, Buildings, ElectricityCache, Environment, Intersections, Lanes, LotOrigin, Lots,
    Map, ParkingSpots, Roads, SpatialMap, TraverseKind, TurnKind,
};

#[derive(Serialize, Deserialize)]
struct MapWithLotOrigins<T, Origins = BTreeMap<BuildingID, LotOrigin>> {
    map: T,
    lot_origins: Origins,
}

#[derive(Serialize, Deserialize)]
struct ReadableMap {
    roads: Roads,
    intersections: Intersections,
    buildings: Buildings,
    lanes: Lanes,
    parking: ParkingSpots,
    lots: Lots,
    environment: Environment,
    external_train_stations: Vec<BuildingID>,
    #[serde(default)]
    import_lane_reserve: bool,
}

impl ReadableMap {
    fn into_serialized(self) -> SerializedMap {
        SerializedMap {
            roads: self.roads,
            intersections: self.intersections,
            buildings: self.buildings,
            lanes: self.lanes,
            parking: self.parking,
            lots: self.lots,
            environment: self.environment,
            external_train_stations: self.external_train_stations,
        }
    }
}

#[derive(Default, Serialize, Deserialize)]
struct SerializedMap {
    pub roads: Roads,
    pub intersections: Intersections,
    pub buildings: Buildings,
    pub lanes: Lanes,
    pub parking: ParkingSpots,
    pub lots: Lots,
    pub environment: Environment,
    pub external_train_stations: Vec<BuildingID>,
}

#[derive(Serialize)]
struct BorrowedMap<'a> {
    roads: &'a Roads,
    intersections: &'a Intersections,
    buildings: &'a Buildings,
    lanes: &'a Lanes,
    parking: &'a ParkingSpots,
    lots: &'a Lots,
    environment: &'a Environment,
    external_train_stations: Cow<'a, [BuildingID]>,
    #[serde(skip_serializing_if = "Option::is_none")]
    import_lane_reserve: Option<bool>,
}

impl Serialize for Map {
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        let import_lane_reserve = serializer
            .is_human_readable()
            .then_some(self.import_lane_reserve);
        let mut external_train_stations = Cow::Borrowed(self.external_train_stations.as_slice());
        // Keep the existing positional encoding for imported Bincode maps.
        if import_lane_reserve.is_none() && self.import_lane_reserve {
            external_train_stations.to_mut().push(BuildingID::null());
        }
        MapWithLotOrigins {
            map: BorrowedMap {
                roads: &self.roads,
                intersections: &self.intersections,
                buildings: &self.buildings,
                lanes: &self.lanes,
                parking: &self.parking,
                lots: &self.lots,
                environment: &self.environment,
                external_train_stations,
                import_lane_reserve,
            },
            lot_origins: &self.lot_origins,
        }
        .serialize(serializer)
    }
}

impl<'de> Deserialize<'de> for Map {
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let mut map = deserialize_map(deserializer, true)?;
        map.restore_prototype_indexes();
        Ok(map)
    }
}

struct SnapshotMap<const MIGRATE_ROUNDABOUT_CLIPS: bool>(Map);

impl<'de, const MIGRATE_ROUNDABOUT_CLIPS: bool> Deserialize<'de>
    for SnapshotMap<MIGRATE_ROUNDABOUT_CLIPS>
{
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        deserialize_map(deserializer, MIGRATE_ROUNDABOUT_CLIPS).map(Self)
    }
}

impl Map {
    /// Decode geometry now and let the simulation restore prototype indexes after validation.
    pub(crate) fn decode_snapshot(data: &[u8], migrate_roundabout_clips: bool) -> io::Result<Self> {
        if migrate_roundabout_clips {
            Bincode::decode_bounded::<SnapshotMap<true>>(data).map(|snapshot| snapshot.0)
        } else {
            Bincode::decode_bounded::<SnapshotMap<false>>(data).map(|snapshot| snapshot.0)
        }
    }

    pub(crate) fn restore_prototype_indexes(&mut self) {
        self.fire_cohorts = self
            .buildings
            .values()
            .filter(|building| crate::souls::events::can_burn(building.kind))
            .map(|building| crate::souls::events::cohort_key(building.id))
            .collect();
        self.water_services = super::WaterServiceCache::from_map(self);
    }
}

fn deserialize_map<'de, D: serde::Deserializer<'de>>(
    deserializer: D,
    migrate_roundabout_clips: bool,
) -> Result<Map, D::Error> {
    let (mut map, lot_origins, import_lane_reserve) = if deserializer.is_human_readable() {
        let MapWithLotOrigins { map, lot_origins } =
            MapWithLotOrigins::<ReadableMap>::deserialize(deserializer)?;
        let imported = map.import_lane_reserve;
        (map.into_serialized(), lot_origins, imported)
    } else {
        let MapWithLotOrigins {
            mut map,
            lot_origins,
        } = MapWithLotOrigins::<SerializedMap>::deserialize(deserializer)?;
        let imported = map.external_train_stations.last().is_some_and(Key::is_null);
        if imported {
            map.external_train_stations.pop();
        }
        (map, lot_origins, imported)
    };
    map.validate_references()
        .map_err(serde::de::Error::custom)?;
    map.validate_spatial_geometry()
        .map_err(serde::de::Error::custom)?;
    map.rebuild_growable_shells()
        .map_err(serde::de::Error::custom)?;
    map.into_map(lot_origins, import_lane_reserve, migrate_roundabout_clips)
        .map_err(serde::de::Error::custom)
}

impl SerializedMap {
    fn rebuild_growable_shells(&mut self) -> Result<(), String> {
        for (id, building) in self.buildings.iter_mut() {
            let Some(site) = building.development() else {
                continue;
            };
            let Some(shell) = site.frozen_shell.as_ref() else {
                continue;
            };
            let invalid = || format!("building {id:?} has invalid frozen shell geometry");
            if !shell.valid_for(&building.obb)
                || shell.fit().base_z() != building.height
                || shell.fit().door() != building.door_pos
            {
                return Err(invalid());
            }
            let (mesh, roof_z) = shell
                .mesh(site.zone, site.floors, site.level)
                .ok_or_else(invalid)?;
            if roof_z != site.roof_z
                || mesh
                    .faces
                    .iter()
                    .flat_map(|(face, _)| face)
                    .any(|p| !p.is_finite())
            {
                return Err(invalid());
            }
            building.mesh = mesh;
        }
        Ok(())
    }

    fn validate_references(&self) -> Result<(), String> {
        // Roadless legacy lanes are checked separately from the lanes used to rebuild roads.
        let mut listed_lanes = BTreeSet::new();
        for (id, road) in self.roads.iter() {
            if road.id != id || road.src == road.dst {
                return Err(format!("road {id:?} has an invalid key or endpoints"));
            }
            for junction in [road.src, road.dst] {
                if self
                    .intersections
                    .get(junction)
                    .is_none_or(|i| !i.roads.contains(&id))
                {
                    return Err(format!(
                        "road {id:?} has an invalid intersection {junction:?}"
                    ));
                }
            }
            let [forward, backward] = road.directed_lanes();
            for (direction, src, dst) in [
                (forward, road.src, road.dst),
                (backward, road.dst, road.src),
            ] {
                for &(lane, kind) in direction {
                    if !listed_lanes.insert(lane)
                        || self.lanes.get(lane).is_none_or(|record| {
                            record.id != lane
                                || record.parent != id
                                || record.kind != kind
                                || record.src != src
                                || record.dst != dst
                        })
                    {
                        return Err(format!("road {id:?} has an invalid lane {lane:?}"));
                    }
                }
            }
            if road.lanes_iter().any(|(_, kind)| kind.is_tram()) {
                let pattern = road.pattern(&self.lanes);
                super::validate_tram_options(&pattern).map_err(|error| {
                    format!("road {id:?} has an invalid tram pattern: {error:?}")
                })?;
            }
            for &building in &road.connected_buildings {
                if self
                    .buildings
                    .get(building)
                    .is_none_or(|b| b.connected_road != Some(id))
                {
                    return Err(format!("road {id:?} has an invalid building {building:?}"));
                }
            }
        }
        for (id, lane) in self.lanes.iter() {
            if lane.kind.is_tram() && !listed_lanes.contains(&id) {
                return Err(format!("lane {id:?} is a roadless tram track"));
            }
        }
        for (id, intersection) in self.intersections.iter() {
            if intersection.id != id {
                return Err(format!("intersection {id:?} has an invalid key"));
            }
            let mut arms = BTreeSet::new();
            for &road in &intersection.roads {
                if !arms.insert(road)
                    || self
                        .roads
                        .get(road)
                        .is_none_or(|r| r.src != id && r.dst != id)
                {
                    return Err(format!("intersection {id:?} has an invalid road {road:?}"));
                }
            }
            for turn in intersection.raw_turns() {
                let tram = turn.kind == TurnKind::Tram;
                let [src, dst] = [turn.id.src, turn.id.dst].map(|lane| self.lanes.get(lane));
                let track = |lane: Option<&super::Lane>| lane.is_some_and(|lane| lane.kind.is_tram());
                if (tram || track(src) || track(dst))
                    && (!tram || !track(src) || !track(dst) || turn.id.bidirectional
                        || src.is_none_or(|lane| lane.dst != id)
                        || dst.is_none_or(|lane| lane.src != id))
                {
                    return Err(format!("intersection {id:?} has an invalid tram turn"));
                }
                // The routing graph skips dangling endpoints in legacy snapshots.
                if turn.id.parent != id
                    || ![turn.id.src, turn.id.dst].into_iter().all(|key| {
                        self.lanes
                            .get(key)
                            .is_none_or(|lane| lane.src == id || lane.dst == id)
                    })
                    || !valid_path(&turn.points)
                {
                    return Err(format!(
                        "intersection {id:?} has an invalid turn lane or path"
                    ));
                }
            }
        }
        for (id, building) in self.buildings.iter() {
            if let Some(road) = building.connected_road {
                if self
                    .roads
                    .get(road)
                    .is_none_or(|r| r.is_walking_path() || !r.connected_buildings.contains(&id))
                {
                    return Err(format!("building {id:?} has an invalid road {road:?}"));
                }
            }
        }
        Ok(())
    }

    fn validate_spatial_geometry(&self) -> Result<(), String> {
        // Grid cell coordinates must stay bounded even when all points in a
        // malformed record are equal and its cached length is therefore finite.
        let world = self.environment.bounds().ur;
        let index_limit =
            world.x.max(world.y) + crate::NewGameOptions::MAX_TERRAIN_CHUNKS as f32 * 512.0;
        for (id, road) in self.roads.iter() {
            if !road.width.is_finite() || road.width < 0.0 {
                return Err(format!("road {id:?} has an invalid width"));
            }
            let radius = Vec2::splat(road.width * 5.0 + 2.0);
            let valid = |points: &geom::PolyLine3, min_len| {
                points.len() >= min_len
                    && points.length().is_finite()
                    && points.length() >= 0.0
                    && points.iter().all(|point| {
                        point.is_finite()
                            && (point.xy() - radius).is_finite()
                            && (point.xy() + radius).is_finite()
                    })
                    && points
                        .segments()
                        .map(|segment| segment.src.distance(segment.dst))
                        .sum::<f32>()
                        .is_finite()
            };
            if !valid(&road.points, 2) || !valid(road.interfaced_points(), 1) {
                return Err(format!("road {id:?} has an invalid polyline"));
            }
            let raw_bounds = road
                .points()
                .bbox()
                .flatten()
                .expand(road.width * 5.0 + 2.0);
            let deck_bounds = super::road_support_bounds(road);
            if !raw_bounds.contains(deck_bounds.ll)
                || !raw_bounds.contains(deck_bounds.ur)
                || raw_bounds.ll.x < -index_limit
                || raw_bounds.ll.y < -index_limit
                || raw_bounds.ur.x > index_limit
                || raw_bounds.ur.y > index_limit
                || !deck_bounds.size().is_finite()
            {
                return Err(format!("road {id:?} has invalid deck index bounds"));
            }
        }
        for (id, lane) in self.lanes.iter() {
            if lane.id != id
                || !valid_path(&lane.points)
                || !lane.dist_from_bottom.is_finite()
                || !lane.speed_limit.is_finite()
            {
                return Err(format!("lane {id:?} has invalid geometry"));
            }
        }
        for (id, intersection) in self.intersections.iter() {
            let bounds = intersection.bcircle();
            let radius = Vec2::splat(bounds.radius);
            if bounds.radius < 0.0
                || !(bounds.center - radius).is_finite()
                || !(bounds.center + radius).is_finite()
            {
                return Err(format!("intersection {id:?} has invalid spatial bounds"));
            }
        }
        for (id, building) in self.buildings.iter() {
            if building.id != id
                || !building.door_pos.is_finite()
                || !building.height.is_finite()
                || building.obb.corners.iter().any(|point| !point.is_finite())
                || !super::valid_building_index_bounds(building.obb.bbox())
                || building
                    .zone
                    .as_ref()
                    .is_some_and(|zone| zone.validated_area().is_none())
            {
                return Err(format!("building {id:?} has invalid spatial bounds"));
            }
        }
        let mut lot_memberships = 0;
        for (id, lot) in self.lots.iter() {
            let bad_bounds = || format!("lot {id:?} has invalid spatial bounds");
            if lot.shape.corners.iter().any(|point| {
                !point.is_finite() || point.x.abs() > index_limit || point.y.abs() > index_limit
            }) {
                return Err(bad_bounds());
            }
            lot_memberships += super::spatial_map::validated_lot_memberships(lot.shape.bbox())
                .ok_or_else(bad_bounds)?;
            if lot_memberships > super::spatial_map::MAX_LOT_MEMBERSHIPS {
                return Err("lot spatial membership limit exceeded".to_owned());
            }
        }
        Ok(())
    }

    fn into_map(
        mut self,
        lot_origins: BTreeMap<BuildingID, LotOrigin>,
        import_lane_reserve: bool,
        migrate_roundabout_clips: bool,
    ) -> Result<Map, String> {
        let requested_roundabouts: Vec<_> = self
            .intersections
            .values()
            .filter(|junction| junction.is_roundabout())
            .map(|junction| junction.id)
            .collect();
        for junction in self.intersections.values_mut() {
            junction.index_crosswalks();
        }
        let spatial_map = mk_spatial_map(&self);
        let fire_cohorts = self
            .buildings
            .values()
            .filter(|building| crate::souls::events::can_burn(building.kind))
            .map(|building| crate::souls::events::cohort_key(building.id))
            .collect();
        let mut lots_by_road = BTreeMap::<_, std::collections::BTreeSet<_>>::new();
        for (id, lot) in self.lots.iter() {
            lots_by_road.entry(lot.parent).or_default().insert(id);
        }
        let surface_lot_count = self
            .buildings
            .values()
            .filter(|building| matches!(building.kind, crate::map::BuildingKind::ParkingLot { .. }))
            .count();
        let mut m = Map {
            surface_lot_count,
            fire_cohorts,
            service_site_observer: Default::default(),
            roads: self.roads.into(),
            lanes: self.lanes.into(),
            intersections: self.intersections.into(),
            buildings: self.buildings.into(),
            spatial_map: spatial_map.into(),
            lots: self.lots.into(),
            lots_by_road,
            parking: self.parking,
            environment: self.environment.into(),
            external_train_stations: self.external_train_stations,
            import_lane_reserve,
            lot_origins,
            ..Map::empty()
        };
        m.count_tram_roads();
        m.rebuild_tram_lanes();
        if m.has_tram_tracks() {
            let joints: Vec<_> = m.intersections.iter().filter_map(|(id, joint)| {
                (super::turn_policy::tram_arm_count(joint, &m.roads) != 0).then_some(id)
            }).collect();
            for id in &joints {
                let saved = m.intersections[*id].clone();
                super::traffic_control::repair_tram_policy(&mut m.intersections[*id], &m.roads);
                m.refresh_junction_paths(*id, true);
                let check_turn = |turn: &&super::Turn| {
                    turn.kind == TurnKind::Tram || !saved.is_roundabout()
                };
                let canonical = &m.intersections[*id];
                let same_turn = |(a, b): (&super::Turn, &super::Turn)| {
                    a.id == b.id && a.kind == b.kind
                        && a.points.as_slice() == b.points.as_slice()
                        && a.points.length() == b.points.length()
                };
                let saved_turns = saved.raw_turns().filter(check_turn);
                let canonical_turns = canonical.raw_turns().filter(check_turn);
                if saved.raw_turns().filter(check_turn).count()
                    != canonical.raw_turns().filter(check_turn).count()
                    || !saved_turns.zip(canonical_turns).all(same_turn)
                {
                    return Err(format!("intersection {id:?} has invalid saved tram junction turns"));
                }
            }
            let mut work = m.tram_validation_work();
            super::validate_saved_tram_decks(&m, &mut work)
                .map_err(|error| format!("invalid saved tram deck: {error}"))?;
            super::turn_policy::validate_tram_network(&m, m.roads.keys(), joints, &mut work)
                .map_err(|error| format!("invalid saved tram geometry: {error:?}"))?;
        }
        let mut previous_paths = BTreeMap::new();
        // Reapplying the import reserve to already clipped roads can shift
        // their endpoints. Current snapshots already carry the finished clips.
        if migrate_roundabout_clips {
            for &id in &requested_roundabouts {
                remember_turns(&m.intersections[id], &mut previous_paths);
                let changed = super::roundabout_changed_clips(&m, id)
                    .map_err(|error| format!("could not rebuild roundabout {id:?}: {error}"))?;
                for road in &changed {
                    let road = &m.roads[*road];
                    for (lane, _) in road.lanes_iter() {
                        previous_paths
                            .entry(TraverseKind::Lane(lane))
                            .or_insert_with(|| m.lanes[lane].points.as_slice().to_vec());
                    }
                    for junction in [road.src, road.dst] {
                        remember_turns(&m.intersections[junction], &mut previous_paths);
                    }
                }
                if !changed.is_empty() {
                    m.invalidate(id);
                }
            }
        }
        for id in requested_roundabouts {
            // Current-layout loads skip the clip migration above, so record the
            // ring's turns here: vehicles and walkers on them are reconciled with
            // whatever the junction ends up with.
            remember_turns(&m.intersections[id], &mut previous_paths);
            m.refresh_junction_paths(id, true);
            // A ring that the roads' mouths leave smaller than the road tool would
            // build for its arms (the imported Lesce Town ring is 7.9 m round four
            // arms) locks under traffic: it is an ordinary junction from here on.
            if m.intersections[id].has_undersized_ring(&m.roads) {
                m.intersections[id].turn_policy.roundabout = None;
                m.refresh_junction_paths(id, true);
            }
        }
        previous_paths.retain(|&traversal, old| {
            let current = match traversal {
                TraverseKind::Lane(id) => m.lanes.get(id).map(|lane| lane.points.as_slice()),
                TraverseKind::Turn(id) => m.intersections[id.parent]
                    .raw_turn(id)
                    .map(|turn| turn.points.as_slice()),
            };
            current != Some(old)
        });
        m.migrated_roundabout_paths = previous_paths;
        m.electricity = ElectricityCache::build(&m);
        for building in m.buildings.values() {
            if building.kind == crate::map::BuildingKind::SiteRemnant {
                m.electricity.remove_object(building.id);
            }
        }
        Ok(m)
    }
}

fn valid_path(points: &geom::PolyLine3) -> bool {
    let length: f32 = points.segments().map(|s| s.src.distance(s.dst)).sum();
    !points.is_empty()
        && points.length().is_finite()
        && points.length() >= 0.0
        && points.iter().all(|p| p.is_finite())
        && length.is_finite()
        && (points.length() - length).abs() <= 0.01 + length * 0.001
}

fn remember_turns(
    junction: &crate::map::Intersection,
    paths: &mut BTreeMap<TraverseKind, Vec<geom::Vec3>>,
) {
    for turn in junction.raw_turns() {
        paths
            .entry(TraverseKind::Turn(turn.id))
            .or_insert_with(|| turn.points.as_slice().to_vec());
    }
}

fn mk_spatial_map(m: &SerializedMap) -> SpatialMap {
    let mut sm = SpatialMap::default();
    for b in m.buildings.values() {
        sm.insert(b);
    }
    for r in m.roads.values() {
        sm.insert(r);
    }
    for i in m.intersections.values() {
        sm.insert(i);
        sm.set_additional_occupancy(i.id.into(), super::junction_support_bounds(i, &m.roads));
    }
    for l in m.lots.values() {
        sm.insert(l);
    }
    sm
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::map::{LanePatternBuilder, Lot, LotKind, MapProject, RoadID};
    use common::saveload::{Bincode, Encoder, JSON};
    use geom::{vec3, PolyLine3, Vec3};

    fn serialized_map_with_road() -> (MapWithLotOrigins<SerializedMap>, RoadID) {
        let mut map = Map::empty();
        let (_, road) = map
            .make_connection(
                MapProject::ground(vec3(10.0, 10.0, 0.0)),
                MapProject::ground(vec3(150.0, 10.0, 0.0)),
                None,
                &LanePatternBuilder::default().build(),
            )
            .unwrap();

        (
            MapWithLotOrigins {
                map: Bincode::decode(&Bincode::encode(&map).unwrap())
                    .map(|data: MapWithLotOrigins<SerializedMap>| data.map)
                    .unwrap(),
                lot_origins: BTreeMap::new(),
            },
            road,
        )
    }

    #[test]
    fn p7_spatial_load_bounds() {
        let (mut serialized, road) = serialized_map_with_road();
        serialized.map.lots.insert_with_key(|id| Lot {
            id,
            parent: road,
            shape: geom::OBB::new(Vec2::ZERO, Vec2::X, 50_000.0, 1.0),
            height: 0.0,
            kind: LotKind::Unassigned,
        });
        let bytes = Bincode::encode(&serialized).unwrap();
        let error = Bincode::decode::<Map>(&bytes).err().expect("oversized lot");
        assert!(error.to_string().contains("lot"), "{error}");
    }

    #[test]
    fn w1_water_readable_map_stops_before_excess_stroke_payload() {
        let map = String::from_utf8(JSON::encode(&Map::empty()).unwrap()).unwrap();
        let points = vec!["0"; crate::map::MAX_WATER_VERTICES].join(",");
        let extra = "x".repeat(24 * 1024);
        let bodies = format!(
            r#""bodies":[{{"id":1,"level_dm":0,"shape":{{"River":{{"stroke":[{},"{}"],"width_m":32}}}}}}]"#,
            points, extra
        );
        let input = map.replacen(r#""bodies":[]"#, &bodies, 1);
        let mut reader = input.as_bytes();
        let error = JSON::decode_reader::<Map>(&mut reader).err().unwrap();
        assert!(
            reader.len() >= extra.len(),
            "consumed the excess stroke payload"
        );
        assert!(
            error.to_string().contains("water record limit exceeded"),
            "{error}"
        );
    }

    #[test]
    fn osm_trim_mode_round_trips_and_defaults_to_ordinary() {
        let legacy = MapWithLotOrigins::<SerializedMap> {
            map: SerializedMap::default(),
            lot_origins: BTreeMap::new(),
        };
        let legacy_bytes = Bincode::encode(&legacy).unwrap();
        let mut ordinary = Bincode::decode::<Map>(&legacy_bytes).unwrap();
        assert!(!ordinary.import_lane_reserve);
        assert_eq!(Bincode::encode(&ordinary).unwrap(), legacy_bytes);
        let legacy_json = JSON::encode(&legacy).unwrap();
        assert!(
            !JSON::decode::<Map>(&legacy_json)
                .unwrap()
                .import_lane_reserve
        );

        ordinary.import_lane_reserve = true;
        assert!(ordinary.clone().import_lane_reserve);
        let imported = Bincode::decode::<Map>(&Bincode::encode(&ordinary).unwrap()).unwrap();
        assert!(imported.import_lane_reserve);
        assert!(imported.external_train_stations.is_empty());
        let imported = JSON::decode::<Map>(&JSON::encode(&ordinary).unwrap()).unwrap();
        assert!(imported.import_lane_reserve);
    }

    #[test]
    fn corrupt_serialized_map_references_are_rejected() {
        let (mut serialized, road) = serialized_map_with_road();
        let map = &mut serialized.map;
        map.intersections.remove(map.roads[road].src);
        let bytes = Bincode::encode(&serialized).unwrap();
        let error = Bincode::decode::<Map>(&bytes)
            .err()
            .expect("missing road intersection");
        assert!(
            error.to_string().contains("invalid intersection"),
            "{error}"
        );
    }

    #[test]
    fn roadtools_rejects_inconsistent_serialized_lane_records() {
        for damage in 0..4 {
            let (mut serialized, road_id) = serialized_map_with_road();
            let map = &mut serialized.map;
            let lane_id = map.roads[road_id].lanes_iter().next().unwrap().0;
            let lane = &mut map.lanes[lane_id];
            match damage {
                0 => lane.parent = RoadID::null(),
                1 => lane.src = super::super::IntersectionID::null(),
                2 => {
                    lane.points =
                        Bincode::decode(&Bincode::encode(&(&[] as &[Vec3], 0.0_f32)).unwrap())
                            .unwrap()
                }
                _ => lane.points = PolyLine3::new(vec![Vec3::ZERO, vec3(f32::NAN, 0.0, 0.0)]),
            }
            let bytes = Bincode::encode(&serialized).unwrap();
            let error = Bincode::decode::<Map>(&bytes)
                .err()
                .expect("accepted corrupt lane");
            assert!(error.to_string().contains("lane"), "{error}");
        }
    }

    #[test]
    fn invalid_serialized_road_polylines_are_rejected() {
        let (mut serialized, road) = serialized_map_with_road();
        for points in [
            &[][..],
            &[Vec3::ZERO],
            &[Vec3::ZERO, vec3(1.0, 0.0, f32::NAN)],
        ] {
            // Encode the fields directly because PolyLine3::new requires at least one point.
            let polyline = Bincode::encode(&(points, 0.0_f32)).unwrap();
            serialized.map.roads[road].points = Bincode::decode::<PolyLine3>(&polyline).unwrap();

            let bytes = Bincode::encode(&serialized).unwrap();
            let error = Bincode::decode::<Map>(&bytes)
                .err()
                .expect("invalid polyline");
            assert!(error.to_string().contains("polyline"), "{error}");
        }
    }
}

#[cfg(test)]
mod tram_map_load_tests {
    use super::*;
    use crate::map::{LaneDirection, LaneKind, LanePatternBuilder, RoadSegmentKind};
    use crate::Simulation;
    use common::saveload::{Bincode, Encoder};
    use geom::{vec3, PolyLine3, Vec3};

    #[test]
    fn p8_tram_spine_load_preserves_valid_auto_signals() {
        use crate::map::LightPolicy;

        crate::tests::init_test_simulation();
        let sim = Simulation::new_authored_flat(2, 66).unwrap();
        let mut map = sim.map_mut();
        let joint = map.add_intersection(vec3(250.0, 250.0, 10.0));
        let track = LanePatternBuilder::tram(1).unwrap();
        let ordinary = LanePatternBuilder::new().parking(false).build();
        let ends = [
            map.add_intersection(vec3(100.0, 250.0, 10.0)),
            map.add_intersection(vec3(400.0, 250.0, 10.0)),
            map.add_intersection(vec3(250.0, 400.0, 10.0)),
        ];
        let roads = [
            map.connect(ends[0], joint, &track, RoadSegmentKind::Straight).unwrap(),
            map.connect(joint, ends[1], &track, RoadSegmentKind::Straight).unwrap(),
            map.connect(joint, ends[2], &ordinary, RoadSegmentKind::Straight).unwrap(),
        ];
        map.finalize_import(&[joint, ends[0], ends[1], ends[2]], &roads);
        map.try_update_intersection(joint, |joint| joint.light_policy = LightPolicy::Auto).unwrap();
        let bytes = Bincode::encode(&*map).unwrap();
        let resumed = Bincode::decode::<Map>(&bytes).unwrap();
        assert_eq!(resumed.intersections()[joint].light_policy, LightPolicy::Auto);
        assert_eq!(Bincode::encode(&resumed).unwrap(), bytes);
    }

    #[test]
    fn p8_tram_fix_accepts_equivalent_signal_policies() {
        use crate::map::LightPolicy;
        use crate::world_command::{CommandOutcomes, WorldCommand};

        crate::tests::init_test_simulation();
        let mut sim = Simulation::new_authored_flat(2, 66).unwrap();
        let (joint, turn) = {
            let mut map = sim.map_mut();
            let joint = map.add_intersection(vec3(250.0, 250.0, 10.0));
            let ends = [
                map.add_intersection(vec3(100.0, 250.0, 10.0)),
                map.add_intersection(vec3(400.0, 250.0, 10.0)),
                map.add_intersection(vec3(250.0, 400.0, 10.0)),
            ];
            let track = LanePatternBuilder::tram(1).unwrap();
            let ordinary = LanePatternBuilder::new().parking(false).build();
            let roads = [
                map.connect(ends[0], joint, &track, RoadSegmentKind::Straight).unwrap(),
                map.connect(joint, ends[1], &track, RoadSegmentKind::Straight).unwrap(),
                map.connect(joint, ends[2], &ordinary, RoadSegmentKind::Straight).unwrap(),
            ];
            map.finalize_import(&[joint, ends[0], ends[1], ends[2]], &roads);
            map.try_update_intersection(joint, |joint| joint.light_policy = LightPolicy::Auto).unwrap();
            (joint, map.intersections()[joint].turn_policy)
        };
        WorldCommand::MapUpdateIntersectionPolicy { inter: joint, turn, light: LightPolicy::Lights }.apply(&mut sim);
        assert!(sim.read::<CommandOutcomes>().rejections_for(0).is_empty());
        assert_eq!(sim.map().intersections()[joint].light_policy, LightPolicy::Lights);
    }

    #[test]
    fn p8_tram_fix_load_refuses_off_deck_turn_geometry() {
        crate::tests::init_test_simulation();
        let sim = Simulation::new_authored_flat(2, 66).unwrap();
        let mut map = sim.map_mut();
        let a = map.add_intersection(vec3(100.0, 100.0, 10.0));
        let b = map.add_intersection(vec3(250.0, 100.0, 10.0));
        let c = map.add_intersection(vec3(400.0, 100.0, 10.0));
        let pat = LanePatternBuilder::tram(0).unwrap();
        let ab = map.connect(a, b, &pat, RoadSegmentKind::Straight).unwrap();
        let bc = map.connect(b, c, &pat, RoadSegmentKind::Straight).unwrap();
        map.finalize_import(&[a, b, c], &[ab, bc]);
        let turn = map.intersections()[b].turns().find(|turn| turn.kind == TurnKind::Tram).unwrap();
        let mut bytes = Bincode::encode(&*map).unwrap();
        Bincode::decode::<Map>(&bytes).unwrap();
        let valid = Bincode::encode(turn).unwrap();
        let mut invalid = turn.clone();
        invalid.points = PolyLine3::new(turn.points.iter().map(|p| *p - Vec3::Z * 40.0).collect());
        let invalid = Bincode::encode(&invalid).unwrap();
        let index = bytes.windows(valid.len()).position(|window| window == valid).unwrap();
        bytes.splice(index..index + valid.len(), invalid);
        assert!(Bincode::decode::<Map>(&bytes).is_err());
    }

    #[test]
    fn p8_tram_spine_load_rejects_off_deck_track() {
        crate::tests::init_test_simulation();
        let sim = Simulation::new_authored_flat(2, 66).unwrap();
        let mut map = sim.map_mut();
        let a = map.add_intersection(vec3(100.0, 100.0, 10.0));
        let b = map.add_intersection(vec3(250.0, 100.0, 10.0));
        let track = LanePatternBuilder::tram(0).unwrap();
        let road = map.connect(a, b, &track, RoadSegmentKind::Straight).unwrap();
        map.finalize_import(&[a, b], &[road]);
        let valid = Bincode::encode(&*map).unwrap();
        Bincode::decode::<Map>(&valid).unwrap();
        let lanes: Vec<_> = map.roads()[road].lanes_iter()
            .filter_map(|(id, kind)| kind.is_tram().then_some(id)).collect();
        for id in lanes {
            let displaced = map.lanes[id].points.iter().map(|point| *point - Vec3::Z * 40.0).collect();
            map.lanes[id].points = PolyLine3::new(displaced);
        }
        let invalid = Bincode::encode(&*map).unwrap();
        assert!(Bincode::decode::<Map>(&invalid).is_err());
    }

    #[test]
    fn p8_tram_map_load_rejects_a_track_without_its_sidewalk() {
        crate::tests::init_test_simulation();
        let sim = Simulation::new_authored_flat(2, 66).unwrap();
        let mut map = sim.map_mut();
        let a = map.add_intersection(vec3(100.0, 100.0, 10.0));
        let b = map.add_intersection(vec3(250.0, 100.0, 10.0));
        let track = LanePatternBuilder::tram(0).unwrap();
        let road = map.connect(a, b, &track, RoadSegmentKind::Straight).unwrap();
        map.finalize_import(&[a, b], &[road]);
        let valid = Bincode::encode(&*map).unwrap();
        Bincode::decode::<Map>(&valid).expect("a valid tram map round-trips");

        let [forward, backward] = map.roads()[road].directed_lanes();
        let replacement: Vec<_> = forward
            .iter().copied().rev().filter(|&(_, kind)| kind != LaneKind::Walking)
            .map(|(id, kind)| (id, kind, LaneDirection::Forward))
            .chain(backward.iter().map(|&(id, kind)| (id, kind, LaneDirection::Backward)))
            .collect();
        map.roads[road].install_lane_keys(replacement);
        let invalid = Bincode::encode(&*map).unwrap();
        let error = Bincode::decode::<Map>(&invalid).err().expect("missing tram-side sidewalk");
        assert!(error.to_string().contains("MissingSidewalk"), "{error}");
    }
}
