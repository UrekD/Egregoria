use rustc_hash::FxHasher;
use std::any::TypeId;
use std::hash::{BuildHasher, Hash, Hasher};

pub fn hash_iter<I>(iter: I) -> u64
where
    I: IntoIterator,
    I::Item: Hash,
{
    let mut hasher = FxHasher::default();
    for item in iter {
        item.hash(&mut hasher);
    }
    hasher.finish()
}

#[inline]
pub fn hash_u64<T>(obj: T) -> u64
where
    T: Hash,
{
    let mut hasher = FxHasher::default();
    obj.hash(&mut hasher);
    hasher.finish()
}

#[inline]
/// Hashes the object's type plus content to make sure that the hash is unique even across zero sized types
pub fn hash_type_u64<T>(obj: &T) -> u64
where
    T: Hash + 'static,
{
    let mut hasher = FxHasher::default();
    TypeId::of::<T>().hash(&mut hasher);
    obj.hash(&mut hasher);
    hasher.finish()
}

pub type FastMap<K, V> = rustc_hash::FxHashMap<K, V>;
pub type FastSet<V> = rustc_hash::FxHashSet<V>;

pub fn fastmap_with_capacity<K, V>(cap: usize) -> FastMap<K, V> {
    FastMap::with_capacity_and_hasher(cap, Default::default())
}

pub fn fastset_with_capacity<V>(cap: usize) -> FastSet<V> {
    FastSet::with_capacity_and_hasher(cap, Default::default())
}

pub type TransparentMap<K, V> = std::collections::HashMap<K, V, TransparentHasherU64>;

pub fn transparentmap_with_capacity<K, V>(cap: usize) -> TransparentMap<K, V> {
    TransparentMap::with_capacity_and_hasher(cap, Default::default())
}

pub fn transparentmap<K, V>() -> TransparentMap<K, V> {
    TransparentMap::with_hasher(Default::default())
}
#[derive(Default)]
pub struct TransparentHasherU64(u64);

impl Hasher for TransparentHasherU64 {
    fn finish(&self) -> u64 {
        self.0
    }

    fn write(&mut self, _: &[u8]) {
        panic!("can only use u64 for transparenthasher")
    }

    fn write_u64(&mut self, i: u64) {
        self.0 = i;
    }
}

impl BuildHasher for TransparentHasherU64 {
    type Hasher = TransparentHasherU64;

    fn build_hasher(&self) -> Self::Hasher {
        TransparentHasherU64(self.0)
    }
}

/// Odd 64-bit golden-ratio constant used to spread a salt before it is folded in.
const MIX64_SALT_MUL: u64 = 0x9e37_79b9_7f4a_7c15;

/// SplitMix64 finaliser over `bits ^ salt * GOLDEN`.
///
/// Chains: `mix64(mix64(a, b), c)` folds three words, and `mix64(x, 0)` is the bare finaliser.
/// This is the exact computation `GrowableForm::seeded` used inline (extracted unchanged).
/// The result depends only on the arguments, so positional seeds built from it are stable.
#[inline]
pub const fn mix64(bits: u64, salt: u64) -> u64 {
    let mut bits = bits ^ salt.wrapping_mul(MIX64_SALT_MUL);
    bits = (bits ^ (bits >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    bits = (bits ^ (bits >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    bits ^ (bits >> 31)
}

#[cfg(test)]
mod tests {
    use super::mix64;

    /// Verbatim copy of the inline code that `GrowableForm::seeded` used before the extraction.
    fn old_inline(xy: u64, salt: u64) -> u64 {
        let mut bits = xy ^ salt.wrapping_mul(0x9e37_79b9_7f4a_7c15);
        bits = (bits ^ (bits >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        bits = (bits ^ (bits >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        bits ^= bits >> 31;
        bits
    }

    #[test]
    fn mix64_matches_old_inline_seeded_code() {
        let mut xy = 0x0123_4567_89ab_cdef_u64;
        for salt in 0..64u64 {
            for _ in 0..64 {
                xy = xy
                    .wrapping_mul(6364136223846793005)
                    .wrapping_add(1442695040888963407);
                assert_eq!(mix64(xy, salt), old_inline(xy, salt));
            }
        }
        for xy in [0, 1, u64::MAX, 1 << 63] {
            for salt in [0, 1, 15, u64::MAX] {
                assert_eq!(mix64(xy, salt), old_inline(xy, salt));
            }
        }
    }

    #[test]
    fn mix64_pinned_values() {
        // Pins the output so an accidental constant change fails loudly.
        assert_eq!(mix64(0, 0), 0);
        assert_eq!(mix64(1, 0), old_inline(1, 0));
        assert_ne!(mix64(1, 0), mix64(2, 0));
        assert_ne!(mix64(mix64(1, 2), 3), mix64(mix64(1, 3), 2));
    }
}
