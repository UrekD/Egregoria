use crate::world::Entity;
use crate::Simulation;
use std::cell::Cell;
use std::sync::Mutex;

/// Who is enqueueing: `chunk` 0 is the owner outside any pooled pass, chunk
/// `i + 1` is chunk `i` of a pooled pass, `seq` counts this thread's pushes.
/// The owner's counter never resets, so its pushes keep enqueue order; a
/// chunk's counter restarts at zero for every chunk it runs.
#[derive(Clone, Copy, Default)]
struct Producer {
    chunk: u32,
    seq: u64,
}

thread_local! {
    static PRODUCER: Cell<Producer> = const { Cell::new(Producer { chunk: 0, seq: 0 }) };
}

fn next_key() -> (u32, u64) {
    PRODUCER.with(|producer| {
        let mut state = producer.get();
        let key = (state.chunk, state.seq);
        state.seq += 1;
        producer.set(state);
        key
    })
}

/// Tags every command pushed on this thread with chunk `index` until dropped.
pub(crate) struct ChunkProducer(Producer);

pub(crate) fn enter_chunk(index: usize) -> ChunkProducer {
    let chunk = u32::try_from(index + 1).expect("chunk index");
    let outer = PRODUCER.with(|producer| producer.replace(Producer { chunk, seq: 0 }));
    // A nested pass would reset the tag, and ties would then fall back to
    // completion order.
    debug_assert_eq!(outer.chunk, 0, "pooled passes do not nest");
    ChunkProducer(outer)
}

impl Drop for ChunkProducer {
    fn drop(&mut self) {
        PRODUCER.with(|producer| producer.set(self.0));
    }
}

pub trait SimDrop: Entity {
    fn sim_drop(self, id: Self::ID, sim: &mut Simulation);
}

type ExecType = Box<dyn for<'a> FnOnce(&'a mut Simulation) + Send>;

pub struct ParCommandBuffer<E: SimDrop> {
    to_kill: Mutex<Vec<E::ID>>,
    exec_ent: Mutex<Vec<(E::ID, (u32, u64), ExecType)>>,
}

impl<E: SimDrop> Default for ParCommandBuffer<E> {
    fn default() -> Self {
        Self {
            to_kill: Default::default(),
            exec_ent: Default::default(),
        }
    }
}

#[allow(clippy::unwrap_used)]
impl<E: SimDrop> ParCommandBuffer<E> {
    pub fn kill(&self, e: E::ID) {
        self.to_kill.lock().unwrap().push(e);
    }

    pub fn kill_all(&self, e: &[E::ID]) {
        self.to_kill.lock().unwrap().extend_from_slice(e);
    }

    pub fn exec_ent(&self, e: E::ID, f: impl for<'a> FnOnce(&'a mut Simulation) + 'static + Send) {
        let key = next_key();
        self.exec_ent.lock().unwrap().push((e, key, Box::new(f)));
    }

    pub fn exec_on<T: Send + Sync + 'static>(
        &self,
        e: E::ID,
        f: impl for<'a> FnOnce(&'a mut T) + 'static + Send,
    ) {
        self.exec_ent(e, move |sim| {
            f(&mut *sim.write::<T>());
        })
    }

    /// Applies queued deletions and callbacks. Returns whether any work was queued.
    pub fn apply(sim: &mut Simulation) -> bool {
        profiling::scope!("par_command_buffer::apply");
        let mut deleted: Vec<E::ID> = std::mem::take(
            &mut *sim
                .write::<ParCommandBuffer<E>>()
                .to_kill
                .get_mut()
                .unwrap(),
        );

        let had_kills = !deleted.is_empty();
        deleted.sort_unstable();

        for entity in deleted {
            let Some(v) = E::remove(&mut sim.world, entity) else {
                continue;
            };

            E::sim_drop(v, entity, sim);
        }

        let mut exec_ent = std::mem::take(
            &mut *sim
                .write::<ParCommandBuffer<E>>()
                .exec_ent
                .get_mut()
                .unwrap(),
        );

        let had_callbacks = !exec_ent.is_empty();
        // Callbacks run by entity, then by producer (chunk, push order): the
        // order never depends on which thread enqueued first.
        exec_ent.sort_by_key(|(id, key, _)| (*id, *key));

        for (_, _, exec) in exec_ent {
            exec(sim);
        }
        had_kills || had_callbacks
    }
}

#[cfg(test)]
mod tests {
    use super::ParCommandBuffer;
    use crate::tests::TestCtx;
    use crate::world::{HumanEnt, HumanID, VehicleEnt, VehicleID};
    use slotmapd::HopSlotMap;

    #[test]
    fn scale_s6_callbacks_run_by_entity_then_push_order() {
        let mut sim = TestCtx::new().g;
        sim.insert(Vec::<usize>::new());

        let mut ids = HopSlotMap::<VehicleID, ()>::with_key();
        let first = ids.insert(());
        let second = ids.insert(());
        let third = ids.insert(());
        ids.remove(first).unwrap();
        let reused = ids.insert(());
        let keys = [
            first,
            second,
            third,
            reused,
            ids.insert(()),
            ids.insert(()),
            ids.insert(()),
        ];

        {
            let buffer = sim.read::<ParCommandBuffer<VehicleEnt>>();
            for ordinal in 0..64 {
                let key = keys[(ordinal * 5) % keys.len()];
                buffer.exec_on(key, move |trace: &mut Vec<usize>| trace.push(ordinal));
            }
        }
        sim.apply_commands([]);
        // Callbacks run by entity, and by push order within an entity.
        let mut sorted = keys;
        sorted.sort();
        let expected: Vec<usize> = sorted
            .iter()
            .flat_map(|&key| (0..64).filter(move |ordinal| keys[(ordinal * 5) % keys.len()] == key))
            .collect();
        assert_eq!(sim.read::<Vec<usize>>().as_slice(), expected);

        sim.write::<Vec<usize>>().clear();
        sim.read::<ParCommandBuffer<VehicleEnt>>()
            .exec_ent(first, move |sim| {
                sim.write::<Vec<usize>>().push(1);
                sim.read::<ParCommandBuffer<HumanEnt>>()
                    .exec_ent(HumanID::default(), move |sim| {
                        sim.write::<Vec<usize>>().push(2);
                        sim.read::<ParCommandBuffer<VehicleEnt>>()
                            .exec_on(reused, |trace: &mut Vec<usize>| trace.push(3));
                    });
            });
        sim.apply_commands([]);
        assert_eq!(sim.read::<Vec<usize>>().as_slice(), [1, 2, 3]);
    }
}
