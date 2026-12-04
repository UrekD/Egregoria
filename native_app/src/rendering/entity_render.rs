use common::FastMap;
use engine::meshload::load_scaled_mesh;
use engine::{
    FrameContext, GfxContext, InstancedMeshBuilder, MeshBuilder, MeshVertex, SpriteBatchBuilder,
};
use geom::{vec3, LinearColor, Transform, Vec3, V3};
use prototypes::{RenderAsset, RollingStockID, RollingStockPrototype};
use std::time::Instant;

use super::world_snapshot::{ActorId, ActorKind, SelectionView, WorldView};
use crate::gui::selectable::DisplayedVehicle;

pub struct InstancedRender {
    pub path_not_found: SpriteBatchBuilder<true>,
    pub rolling_stock: FastMap<RollingStockID, InstancedMeshBuilder<true>>,
    pub cars: InstancedMeshBuilder<true>,
    // pub locomotives: InstancedMeshBuilder<true>,
    // pub wagons_passenger: InstancedMeshBuilder<true>,
    // pub wagons_freight: InstancedMeshBuilder<true>,
    pub trucks: InstancedMeshBuilder<true>,
    pub buses: InstancedMeshBuilder<true>,
    trams: MeshBuilder<true>,
    pub pedestrians: InstancedMeshBuilder<true>,
}

impl InstancedRender {
    pub fn new(gfx: &mut GfxContext) -> Self {
        defer!(log::info!("finished init of instanced render"));

        let mut rolling_stock = FastMap::default();
        RollingStockPrototype::iter()
            .map(|rail_wagon_proto| (&rail_wagon_proto.asset, rail_wagon_proto.id))
            .filter_map(|(asset, id)| {
                let RenderAsset::Mesh { path } = asset else {
                    None?
                };
                match gfx.mesh(path) {
                    Err(e) => {
                        log::error!("Failed to load mesh {}: {:?}", asset, e);
                        None
                    }
                    Ok(m) => Some((id, m)),
                }
            })
            .for_each(|(id, mesh)| {
                rolling_stock.insert(id, InstancedMeshBuilder::new_ref(&mesh));
            });

        let car = gfx.mesh("simple_car.glb".as_ref()).unwrap();
        InstancedRender {
            path_not_found: SpriteBatchBuilder::new(
                &gfx.texture("assets/sprites/path_not_found.png", "path_not_found"),
                gfx,
            ),

            rolling_stock,

            cars: InstancedMeshBuilder::new_ref(&car),
            // locomotives: InstancedMeshBuilder::new_ref(&gfx.mesh("train.glb".as_ref()).unwrap()),
            // wagons_freight: InstancedMeshBuilder::new_ref(&gfx.mesh("wagon_freight.glb".as_ref()).unwrap()),
            // wagons_passenger: InstancedMeshBuilder::new_ref(&gfx.mesh("wagon.glb".as_ref()).unwrap()),
            trucks: InstancedMeshBuilder::new_ref(&gfx.mesh("truck.glb".as_ref()).unwrap()),
            buses: InstancedMeshBuilder::new(
                load_scaled_mesh(gfx, "truck.glb".as_ref(), 1.5).unwrap(),
            ),
            trams: MeshBuilder::new(gfx.tess_material),
            pedestrians: InstancedMeshBuilder::new_ref(
                &gfx.mesh("pedestrian.glb".as_ref()).unwrap(),
            ),
        }
    }

    pub fn render(
        &mut self,
        view: &WorldView,
        previous: Option<&WorldView>,
        selection: SelectionView,
        displayed: &mut Vec<DisplayedVehicle>,
        fctx: &mut FrameContext<'_>,
    ) {
        profiling::scope!("entity_render::render");
        self.cars.instances.clear();
        self.trucks.instances.clear();
        self.buses.instances.clear();
        self.trams.clear();
        self.pedestrians.instances.clear();
        self.rolling_stock
            .values_mut()
            .for_each(|builder| builder.instances.clear());
        let pair = previous.and_then(|previous| {
            let fraction = view.stamp.interpolation_from(
                previous.stamp,
                Instant::now(),
                view.paused || previous.paused,
            );
            (fraction < 1.0).then_some((previous, fraction))
        });
        let previous_actors: FastMap<_, _> = pair
            .into_iter()
            .flat_map(|(previous, _)| {
                previous
                    .entities
                    .actors
                    .iter()
                    .map(|actor| (actor.id, actor))
            })
            .collect();
        let (elapsed_steps, fraction) = pair.map_or((0, 1.0), |(previous, fraction)| {
            (
                view.stamp.completed_step - previous.stamp.completed_step,
                fraction,
            )
        });

        for actor in &view.entities.actors {
            let instance = previous_actors
                .get(&actor.id)
                .filter(|_| !selection.contains(actor))
                .map_or(actor.pose, |previous| {
                    actor.pose_from(previous, elapsed_steps, fraction)
                });
            let builder = match actor.kind {
                ActorKind::Car => &mut self.cars,
                ActorKind::Truck => &mut self.trucks,
                ActorKind::Bus => &mut self.buses,
                ActorKind::TramSection { length } => {
                    let ActorId::TramSection(_, section) = actor.id else {
                        unreachable!()
                    };
                    let transform = Transform::new_dir(actor.pose.pos, actor.pose.dir);
                    draw_tram_section(
                        &mut self.trams,
                        transform,
                        length,
                        section,
                        actor.pose.tint,
                    );
                    displayed.push(DisplayedVehicle {
                        part: actor.id.entity(),
                        entity: actor.entity(),
                        kind: actor.kind,
                        transform,
                    });
                    continue;
                }
                ActorKind::Pedestrian => {
                    self.pedestrians.instances.push(instance);
                    continue;
                }
                ActorKind::RollingStock(id) => {
                    let Some(builder) = self.rolling_stock.get_mut(&id) else {
                        continue;
                    };
                    builder
                }
            };
            builder.instances.push(instance);
            displayed.push(DisplayedVehicle {
                part: actor.id.entity(),
                entity: actor.entity(),
                kind: actor.kind,
                transform: Transform::new_dir(instance.pos, instance.dir),
            });
        }

        self.path_not_found.clear();
        for &(_, pos, wait) in &view.entities.reroutes {
            let r = wait as f32 / 200.0;
            let off = 1.0 - r;

            let s = 7.0;
            self.path_not_found.push(
                pos + off * 3.0 * V3::Y + 3.0 * V3::Z,
                Vec3::X,
                LinearColor::RED.a(r),
                (s, s),
            );
        }

        if let Some(x) = self.path_not_found.build(fctx.gfx) {
            fctx.objs.push(Box::new(x));
        }
        if let Some(x) = self.cars.build(fctx.gfx) {
            fctx.objs.push(Box::new(x));
        }
        if let Some(x) = self.trucks.build(fctx.gfx) {
            fctx.objs.push(Box::new(x));
        }
        if let Some(x) = self.buses.build(fctx.gfx) {
            fctx.objs.push(Box::new(x));
        }
        if let Some(x) = self.trams.build(fctx.gfx) {
            fctx.objs.push(Box::new(x));
        }
        if let Some(x) = self.pedestrians.build(fctx.gfx) {
            fctx.objs.push(Box::new(x));
        }

        self.rolling_stock.iter_mut().for_each(|(_, imb)| {
            if let Some(x) = imb.build(fctx.gfx) {
                fctx.objs.push(Box::new(x));
            }
        });
    }
}

fn draw_tram_section(
    mesh: &mut MeshBuilder<true>,
    pose: Transform,
    length: f32,
    section: u8,
    tint: LinearColor,
) {
    let half = length * 0.5;
    let left = -pose.dir.perp_up();
    let world = |p: Vec3| pose.pos + p.x * pose.dir + p.y * left + p.z * Vec3::Z;
    let shell = LinearColor::new(0.78, 0.84, 0.81, 1.0);
    let windows = LinearColor::new(0.035, 0.10, 0.15, 1.0);
    let bellows = LinearColor::new(0.10, 0.13, 0.15, 1.0);
    mesh.extend_with(None, |vertices, index| {
        let offset = vertices.len() as u32;
        let mut cuboid = |lo: Vec3, hi: Vec3, color: LinearColor| {
            for (normal, face) in [
                (
                    Vec3::Z,
                    [
                        vec3(lo.x, lo.y, hi.z),
                        vec3(hi.x, lo.y, hi.z),
                        hi,
                        vec3(lo.x, hi.y, hi.z),
                    ],
                ),
                (
                    pose.dir,
                    [
                        vec3(hi.x, lo.y, lo.z),
                        vec3(hi.x, hi.y, lo.z),
                        hi,
                        vec3(hi.x, lo.y, hi.z),
                    ],
                ),
                (
                    -pose.dir,
                    [
                        vec3(lo.x, hi.y, lo.z),
                        lo,
                        vec3(lo.x, lo.y, hi.z),
                        vec3(lo.x, hi.y, hi.z),
                    ],
                ),
                (
                    left,
                    [
                        vec3(hi.x, hi.y, lo.z),
                        vec3(lo.x, hi.y, lo.z),
                        vec3(lo.x, hi.y, hi.z),
                        hi,
                    ],
                ),
                (
                    -left,
                    [
                        lo,
                        vec3(hi.x, lo.y, lo.z),
                        vec3(hi.x, lo.y, hi.z),
                        vec3(lo.x, lo.y, hi.z),
                    ],
                ),
            ] {
                let base = vertices.len() as u32 - offset;
                vertices.extend(face.map(|p| MeshVertex {
                    position: world(p).into(),
                    normal,
                    color: color.into(),
                    ..Default::default()
                }));
                for i in [0, 1, 2, 0, 2, 3] {
                    index(base + i);
                }
            }
        };
        let back = -half + if section != 0 { 0.23 } else { 0.0 };
        let front = half - if section != 2 { 0.23 } else { 0.0 };
        cuboid(vec3(back, -1.5, 0.48), vec3(front, 1.5, 3.45), shell);
        cuboid(vec3(-half, -1.13, 0.20), vec3(half, 1.13, 3.15), bellows);
        cuboid(
            vec3(back - 0.006, -1.505, 0.62),
            vec3(front + 0.006, 1.505, 1.18),
            tint,
        );
        for i in 0..4 {
            let spacing = (front - back) / 4.0;
            let start = back + spacing * i as f32 + 0.18;
            let end = start + spacing - 0.36;
            if end > start {
                cuboid(vec3(start, -1.51, 1.55), vec3(end, 1.51, 2.85), windows);
            }
        }
        if section == 1 {
            cuboid(vec3(-0.66, -0.65, 3.45), vec3(0.66, 0.65, 3.65), bellows);
        } else {
            let end = if section == 0 { back } else { front };
            cuboid(
                vec3(end - 0.01, -1.17, 1.62),
                vec3(end + 0.01, 1.17, 2.88),
                windows,
            );
            let lights = if section == 0 {
                LinearColor::RED
            } else {
                LinearColor::WHITE
            };
            for y in [-0.95, 0.95] {
                cuboid(
                    vec3(end - 0.02, y - 0.16, 0.94),
                    vec3(end + 0.02, y + 0.16, 1.16),
                    lights,
                );
            }
        }
    });
}
