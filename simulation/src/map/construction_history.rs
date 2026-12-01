use super::*;

impl<T> SharedGeometry<T> {
    pub(super) fn same_storage(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.0, &other.0)
    }
}

impl Map {
    /// Pin construction geometry, including the slot allocators and derived spatial indexes.
    pub(crate) fn construction_snapshot(&self) -> Self {
        self.clone_with_spatial(self.spatial_map.clone())
    }

    pub(crate) fn same_construction(&self, saved: &Self) -> bool {
        self.roads.same_storage(&saved.roads)
            && self.lanes.same_storage(&saved.lanes)
            && self.intersections.same_storage(&saved.intersections)
            && self.buildings.same_storage(&saved.buildings)
            && self.lots.same_storage(&saved.lots)
            && self.parking.revision() == saved.parking.revision()
            && self.land_ownership.revision() == saved.land_ownership.revision()
            && self.lot_layout == saved.lot_layout
            && self.junction_rules == saved.junction_rules
            && self.environment.base_revision == saved.environment.base_revision
            && self.environment.water_revision() == saved.environment.water_revision()
    }

    pub(crate) fn construction_changed_trees(&self, saved: &Self) -> bool {
        !self.environment.same_storage(&saved.environment)
    }

    pub(crate) fn construction_size(&self) -> usize {
        // Charge both snapshots in full even when the copy-on-write stores are shared.
        // Include the in-memory tree cost separately from the compact save encoding.
        use common::saveload::{Bincode, Encoder};
        use std::io::{self, Write};
        struct Size(usize);
        impl Write for Size {
            fn write(&mut self, data: &[u8]) -> io::Result<usize> {
                self.0 = self.0.saturating_add(data.len());
                Ok(data.len())
            }

            fn flush(&mut self) -> io::Result<()> {
                Ok(())
            }
        }
        let mut size = Size(0);
        if Bincode::encode_writer(self, &mut size).is_err() {
            return usize::MAX;
        }
        size.0
            .saturating_mul(2)
            .saturating_add(self.environment.trees.len().saturating_mul(64))
    }

    pub(crate) fn restore_construction(
        &mut self,
        saved: &Self,
        replaced: &Self,
        trees: bool,
        topology: bool,
    ) {
        self.roads = saved.roads.clone();
        self.lanes = saved.lanes.clone();
        self.intersections = saved.intersections.clone();
        self.buildings = saved.buildings.clone();
        self.lots = saved.lots.clone();
        self.spatial_map = saved.spatial_map.clone();
        self.parking = saved.parking.clone();
        self.lots_by_road.clone_from(&saved.lots_by_road);
        self.lot_origins.clone_from(&saved.lot_origins);
        self.surface_lots.clone_from(&saved.surface_lots);
        self.surface_lot_count = saved.surface_lot_count;
        self.external_train_stations
            .clone_from(&saved.external_train_stations);
        self.fire_cohorts.clone_from(&saved.fire_cohorts);
        self.ruins.clone_from(&saved.ruins);
        self.ruin_land_value.clone_from(&saved.ruin_land_value);
        self.land_frontage.clone_from(&saved.land_frontage);
        self.roundabouts.clone_from(&saved.roundabouts);
        self.junction_rules.clone_from(&saved.junction_rules);
        self.no_frontage.clone_from(&saved.no_frontage);
        self.electricity.clone_from(&saved.electricity);
        self.electricity.topology_changed();
        self.water_services.clone_from(&saved.water_services);

        if topology {
            self.walking_topology_generation += 1;
            self.driving_policy_generation += 1;
            self.junction_policy_revision += 1;
            self.driving_reachability.take();
            self.walking_routes.take();
        }
        if trees {
            self.environment.trees.clone_from(&saved.environment.trees);
        }
        self.pending_construction_cuts.extend(
            saved
                .pending_construction_cuts
                .iter()
                .chain(&replaced.pending_construction_cuts)
                .copied(),
        );
        self.subscribers.dispatch_clear();
        self.subscribers
            .dispatch_all_terrain(self.environment.chunks().map(|(id, _)| id));
        self.check_invariants();
    }
}
