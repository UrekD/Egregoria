use engine::{GfxContext, InstancedMesh, InstancedMeshBuilder, Mesh, MeshInstance};
use geom::{minmax, Intersect, LinearColor, Polygon, Vec2, AABB, OBB};
use simulation::map::{Building, MAX_ZONE_PERIMETER};
use std::path::Path;

pub(super) const ROW_TILE: &str = "props/solar_panel_row_tile/solar_panel_row_tile.glb";

struct SolarProp {
    bounds: AABB,
    mesh: InstancedMeshBuilder<false>,
}

impl SolarProp {
    fn load(gfx: &mut GfxContext, path: &str) -> Option<Self> {
        let mesh = match gfx.mesh(Path::new(path)) {
            Ok(mesh) => mesh,
            Err(error) => {
                log::error!("Failed to load solar farm prop {path}: {error:?}");
                return None;
            }
        };
        Some(Self {
            bounds: horizontal_bounds(&mesh)?,
            mesh: InstancedMeshBuilder::new_ref(&mesh),
        })
    }
}

pub(super) struct SolarMeshes {
    tile: AABB,
    end: Option<SolarProp>,
    inverter: Option<SolarProp>,
    fence: Option<SolarProp>,
}

impl SolarMeshes {
    pub(super) fn new(gfx: &mut GfxContext, tile: &Mesh) -> Option<Self> {
        Some(Self {
            tile: horizontal_bounds(tile)?,
            end: SolarProp::load(
                gfx,
                "props/solar_panel_row_tile_end/solar_panel_row_tile_end.glb",
            ),
            inverter: SolarProp::load(gfx, "props/solar_inverter/solar_inverter.glb"),
            fence: SolarProp::load(gfx, "props/fence_segment/fence_segment.glb"),
        })
    }

    fn props(&mut self) -> impl Iterator<Item = &mut SolarProp> {
        [&mut self.end, &mut self.inverter, &mut self.fence]
            .into_iter()
            .flatten()
    }

    pub(super) fn clear(&mut self) {
        for prop in self.props() {
            prop.mesh.instances.clear();
        }
    }

    pub(super) fn build(&mut self, gfx: &GfxContext) -> Vec<InstancedMesh> {
        self.props()
            .filter_map(|prop| prop.mesh.build(gfx))
            .collect()
    }

    pub(super) fn append(
        &mut self,
        building: &Building,
        zone: &Polygon,
        principal: Vec2,
        step: [f32; 2],
        filler: &mut InstancedMeshBuilder<false>,
    ) {
        let Some((min, max)) = minmax(zone.iter().map(|p| p.rotated_by(principal.flipy()))) else {
            return;
        };
        let extent = max - min;
        if !extent.is_finite() {
            return;
        }
        let direction = principal.perpendicular();
        let origin = (min + Vec2::splat(0.35)).rotated_by(principal);
        let height = building.height;

        let inverter = self.inverter.as_mut().and_then(|inverter| {
            [building.obb.center(), zone.barycenter()]
                .into_iter()
                .find_map(|pos| {
                    let footprint = model_footprint(inverter.bounds, pos, direction);
                    if !inside_zone(zone, &footprint) {
                        return None;
                    }
                    inverter
                        .mesh
                        .instances
                        .push(instance(pos, direction, height));
                    Some(footprint.expand(0.35))
                })
        });

        let fits = |bounds: AABB, pos| {
            let footprint = model_footprint(bounds.expand(0.25), pos, direction);
            inside_zone(zone, &footprint)
                && inverter.is_none_or(|inverter| !inverter.intersects(&footprint))
        };
        // Bound the walk even for malformed polygons. A valid zone's span in
        // any direction is at most half its perimeter.
        let limit = MAX_ZONE_PERIMETER * 0.5;
        let depth = step[0].max(self.end.as_ref().map_or(0.0, |end| end.bounds.h()));
        let length = step[1];
        let n_rows = (extent.x.min(limit) / depth).ceil() as usize;
        let n_columns = (extent.y.min(limit) / length).ceil() as usize;
        let mut row = Vec::new();
        for i in 0..n_rows {
            row.clear();
            let row_start = origin + principal * ((i as f32 + 0.5) * depth);
            for j in 0..n_columns {
                let pos = row_start - direction * ((j as f32 + 0.5) * length);
                let tile_fits = fits(self.tile, pos);
                let end_fits = self.end.as_ref().is_some_and(|end| fits(end.bounds, pos));
                if tile_fits || end_fits {
                    row.push((j, pos, tile_fits, end_fits));
                }
            }
            for (i, &(column, pos, tile_fits, end_fits)) in row.iter().enumerate() {
                let starts_run = i == 0 || row[i - 1].0 + 1 != column;
                let ends_run = row.get(i + 1).is_none_or(|next| next.0 != column + 1);
                let instance = instance(pos, direction, height);
                if end_fits && (starts_run || ends_run || !tile_fits) {
                    self.end.as_mut().unwrap().mesh.instances.push(instance);
                } else {
                    filler.instances.push(instance);
                }
            }
        }
        if let Some(fence) = &mut self.fence {
            append_fence(fence, zone, height);
        }
    }
}

fn append_fence(fence: &mut SolarProp, zone: &Polygon, height: f32) {
    let ccw = zone
        .segments()
        .map(|edge| edge.src.cross(edge.dst))
        .sum::<f32>()
        > 0.0;
    let width = fence.bounds.w();
    if width <= 0.0 {
        return;
    }
    for edge in zone.segments() {
        let Some(axis) = edge.vec().try_normalize() else {
            continue;
        };
        let inward = axis.perpendicular() * if ccw { -1.0 } else { 1.0 };
        let length = edge.vec().mag();
        let count = ((length - 0.5) / width).floor().max(0.0) as usize;
        let center_x = fence.bounds.center().x;
        let inset = fence.bounds.ll.y.abs().max(fence.bounds.ur.y.abs()) + 0.1;
        let first = edge.center() - (count as f32 * width * 0.5 - width * 0.5) * axis;
        for i in 0..count {
            let pos = first + axis * (i as f32 * width - center_x) + inward * inset;
            if inside_zone(zone, &model_footprint(fence.bounds, pos, axis)) {
                fence.mesh.instances.push(instance(pos, axis, height));
            }
        }
    }
}

fn horizontal_bounds(mesh: &Mesh) -> Option<AABB> {
    mesh.lods
        .iter()
        .map(|lod| lod.aabb3.flatten())
        .reduce(AABB::union)
}

fn model_footprint(bounds: AABB, pos: Vec2, direction: Vec2) -> OBB {
    OBB::from_rotated_aabb(bounds, direction).map(|p| p + pos)
}

fn inside_zone(zone: &Polygon, footprint: &OBB) -> bool {
    footprint
        .corners
        .iter()
        .all(|&corner| zone.contains(corner))
        && !zone.segments().any(|edge| footprint.intersects(&edge))
}

fn instance(pos: Vec2, dir: Vec2, height: f32) -> MeshInstance {
    MeshInstance {
        pos: pos.z(height),
        dir: dir.z0(),
        tint: LinearColor::WHITE,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use geom::vec2;

    #[test]
    fn area1_mesh_clips_extents_at_the_edge_and_across_a_notch() {
        let zone = Polygon(vec![
            vec2(0.0, 0.0),
            vec2(16.0, 0.0),
            vec2(16.0, 16.0),
            vec2(9.0, 16.0),
            vec2(9.0, 6.0),
            vec2(7.0, 6.0),
            vec2(7.0, 16.0),
            vec2(0.0, 16.0),
        ]);
        let tile = AABB::centered(Vec2::ZERO, vec2(9.6, 4.104));
        assert!(inside_zone(
            &zone,
            &model_footprint(tile, vec2(8.0, 3.0), Vec2::X)
        ));
        assert!(!inside_zone(
            &zone,
            &model_footprint(tile, vec2(3.0, 3.0), Vec2::X)
        ));
        let crosses_notch = model_footprint(tile, vec2(8.0, 10.0), Vec2::X);
        assert!(crosses_notch.corners.iter().all(|&p| zone.contains(p)));
        assert!(!inside_zone(&zone, &crosses_notch));
    }
}
