use super::SpatialGrid;
use common::FastMap;
use flat_spatial::cell::CellObject;
use flat_spatial::storage::CellIdx;
use geom::Vec2;
use itertools::Either;
use std::ops::Range;

const SUBDIVISIONS: usize = 4;
const BLOCK_LEN: usize = u64::BITS as usize;

/// Subdivides dense 100 m cells into 25 m bins for one vehicle-decision pass.
/// Bits address positions in the original cell list. Iterating them in ascending
/// order preserves collision tie breaks and the first-neighbour early exit.
pub(super) struct NeighbourIndex<'a> {
    grid: &'a SpatialGrid,
    cells: FastMap<CellIdx, Range<usize>>,
    blocks: Vec<Subcells>,
    side: f32,
}

#[derive(Default)]
struct Subcells {
    columns: [u64; SUBDIVISIONS],
    rows: [u64; SUBDIVISIONS],
}

impl Subcells {
    fn mask(&self, x: (usize, usize), y: (usize, usize)) -> u64 {
        let union = |axis: &[u64; SUBDIVISIONS], (lo, hi)| {
            axis[lo..=hi].iter().fold(0, |mask, bits| mask | bits)
        };
        union(&self.columns, x) & union(&self.rows, y)
    }
}

fn bin(value: f32, origin: f32, side: f32) -> usize {
    // The parent grid puts negative coordinates on a cell edge in the cell
    // below that edge. Keep its membership and order by clamping at the edge.
    (((value - origin) / side) as usize).min(SUBDIVISIONS - 1)
}

impl<'a> NeighbourIndex<'a> {
    #[allow(
        clippy::iter_over_hash_type,
        reason = "each coarse cell has independent masks"
    )]
    pub(super) fn new(grid: &'a SpatialGrid) -> Self {
        let size = grid.storage().cell_size() as f32;
        let side = size / SUBDIVISIONS as f32;
        let mut cells = FastMap::default();
        let mut blocks = Vec::new();
        if grid.len() >= BLOCK_LEN {
            for (&(x, y), cell) in &grid.storage().cells {
                if cell.objs.len() < BLOCK_LEN {
                    continue;
                }
                let origin = Vec2::new(x as f32 * size, y as f32 * size);
                let start = blocks.len();
                for objects in cell.objs.chunks(BLOCK_LEN) {
                    let mut subcells = Subcells::default();
                    for (i, &(_, pos)) in objects.iter().enumerate() {
                        subcells.columns[bin(pos.x, origin.x, side)] |= 1 << i;
                        subcells.rows[bin(pos.y, origin.y, side)] |= 1 << i;
                    }
                    blocks.push(subcells);
                }
                cells.insert((x, y), start..blocks.len());
            }
        }
        Self {
            grid,
            cells,
            blocks,
            side,
        }
    }

    pub(super) fn is_empty(&self) -> bool {
        self.cells.is_empty()
    }

    pub(super) fn query_around(
        &self,
        pos: Vec2,
        radius: f32,
    ) -> impl Iterator<Item = CellObject<Vec2>> + '_ {
        let radius2 = radius * radius;
        self.candidates(pos, radius).filter(move |&(_, other)| {
            let delta = other - pos;
            delta.x * delta.x + delta.y * delta.y < radius2
        })
    }

    fn candidates(&self, pos: Vec2, radius: f32) -> impl Iterator<Item = CellObject<Vec2>> + '_ {
        let storage = self.grid.storage();
        let extent = Vec2::splat(radius);
        let ll = pos - extent;
        let ur = pos + extent;
        let (min_x, min_y) = storage.cell_id(ll);
        let (max_x, max_y) = storage.cell_id(ur);
        // The circular test rounds in f32. Expand only the fine bounds by a
        // ULP so rounding cannot exclude a candidate from an original cell.
        let extent = Vec2::splat(radius.next_up());
        let fine_ll = pos - extent;
        let fine_ur = pos + extent;
        let size = storage.cell_size() as f32;
        (min_y..=max_y)
            .flat_map(move |y| (min_x..=max_x).map(move |x| (x, y)))
            .filter_map(move |id| Some((id, &storage.cell(id)?.objs)))
            .flat_map(move |(id, objects)| {
                let Some(range) = self.cells.get(&id) else {
                    return Either::Left(objects.iter().copied());
                };
                let axis = |lo, hi, cell| {
                    let origin = cell as f32 * size;
                    (
                        bin(f32::next_down(lo), origin, self.side),
                        bin(f32::next_up(hi), origin, self.side),
                    )
                };
                let x = axis(fine_ll.x, fine_ur.x, id.0);
                let y = axis(fine_ll.y, fine_ur.y, id.1);
                let all = (0, SUBDIVISIONS - 1);
                if x == all && y == all {
                    return Either::Left(objects.iter().copied());
                }
                Either::Right(
                    objects
                        .chunks(BLOCK_LEN)
                        .zip(&self.blocks[range.clone()])
                        .flat_map(move |(objects, block)| {
                            let mut mask = block.mask(x, y);
                            std::iter::from_fn(move || {
                                if mask == 0 {
                                    return None;
                                }
                                let i = mask.trailing_zeros() as usize;
                                mask &= mask - 1;
                                Some(objects[i])
                            })
                        }),
                )
            })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::transportation::{TransportGrid, TransportState};
    use geom::vec2;

    #[test]
    fn s4_neighbour_index_prunes_dense_cells_without_reordering() {
        let mut grid = TransportGrid::new(100);
        let mut handles = Vec::new();
        for i in 0..400 {
            // Interleave the subcells and span several rank masks.
            let x = (i * 13 % 20) as f32 * 5.0;
            let y = (i / 20) as f32 * 5.0;
            handles.push(grid.insert(vec2(x, y), TransportState::default()));
        }
        for &handle in handles.iter().step_by(5) {
            grid.set_position(handle, vec2(-100.0, -25.0));
        }
        grid.remove_maintain(handles[399]);
        grid.maintain_deterministic();
        for y in -51..=-20 {
            grid.insert(vec2(-101.0, y as f32), TransportState::default());
        }

        let index = NeighbourIndex::new(&grid);
        let center = vec2(39.0, 38.0);
        let radius = 12.0;
        let extent = Vec2::splat(radius);
        let old_candidates = grid.query(center - extent, center + extent).count();
        assert!(index.candidates(center, radius).count() < old_candidates / 2);

        for center in [center, vec2(0.0, 0.0), vec2(-99.0, -25.0), vec2(50.0, 50.0)] {
            for radius in [1.0, 12.0, 25.0_f32.next_up(), 25.0, 112.0] {
                let expected: Vec<_> = grid.query_around(center, radius).collect();
                let actual: Vec<_> = index.query_around(center, radius).collect();
                assert_eq!(actual, expected, "center {center:?}, radius {radius}");
            }
        }
    }
}
