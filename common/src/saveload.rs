//! This module contains the `Encoder` trait, which is used to serialize and deserialize data.
use serde::de::DeserializeOwned;
use serde::Serialize;
use std::fs::File;
use std::io;
use std::io::{BufReader, BufWriter, ErrorKind, Read, Result, Write};
use std::path::{Path, PathBuf};
use std::sync::OnceLock;

mod atomic;
mod slots;

pub use atomic::{sweep_stale_tmp, write_atomic, AtomicWriteError};
use atomic::{write_staged, Durability};

/// Stream a durable replacement into a buffered file beside the destination.
pub fn write_atomic_with(
    path: &Path,
    write: impl FnOnce(&mut BufWriter<&mut File>) -> Result<()>,
) -> std::result::Result<(), AtomicWriteError> {
    write_staged(path, Durability::Durable, |file| {
        let mut writer = BufWriter::new(file);
        write(&mut writer)?;
        writer.flush()
    })
}
pub use slots::{
    delete_slot, list_slots, list_slots_with_revisions, read_slot_meta, slot_paths,
    write_slot_meta, SlotCamera, SlotEntry, SlotId, SlotIdError, SlotMeta, SlotPaths, SnapshotKind,
    SnapshotRevision,
};

static SAVE_DIR: OnceLock<PathBuf> = OnceLock::new();

#[cfg(test)]
mod slot_tests;

/// Override the root for saves and persisted settings before the first use.
pub fn set_save_dir(path: PathBuf) -> std::result::Result<(), PathBuf> {
    SAVE_DIR.set(path)
}

pub fn save_dir() -> &'static Path {
    SAVE_DIR.get().map_or(Path::new("world"), PathBuf::as_path)
}

/// Move a world and its replay aside without replacing any existing backup.
pub fn backup_save_files(name: &str, version: Option<&str>) -> Result<Vec<PathBuf>> {
    backup_save_files_in(save_dir(), name, version)
}

fn backup_save_files_in(dir: &Path, name: &str, version: Option<&str>) -> Result<Vec<PathBuf>> {
    let version = version
        .map(str::trim)
        .filter(|version| {
            !version.is_empty()
                && version.len() <= 64
                && version
                    .bytes()
                    .all(|b| b.is_ascii_alphanumeric() || b".-+_".contains(&b))
        })
        .unwrap_or("unknown");
    // Move the replay and legacy save before the compressed save so a failed
    // backup can be retried at startup while the refused save is still in place.
    let save_files = [
        format!("{name}_replay.{}", JSONPretty::EXTENSION),
        format!("{name}_replay.{}", CompressedBincode::EXTENSION),
        format!("{name}.{}", Bincode::EXTENSION),
        format!("{name}.{}", CompressedBincode::EXTENSION),
    ];
    let mut files = Vec::new();
    for entry in std::fs::read_dir(dir)? {
        let entry = entry?;
        let filename = entry.file_name();
        let Some(index) = save_files.iter().position(|name| filename == name.as_str()) else {
            continue;
        };
        let kind = entry.file_type()?;
        if kind.is_file() || kind.is_symlink() {
            files.push((index, entry.path()));
        }
    }
    files.sort_by_key(|(index, _)| *index);
    let mut backups = Vec::with_capacity(files.len());
    for (index, source) in files {
        let name = &save_files[index];
        for suffix in 0.. {
            let filename = if suffix == 0 {
                format!("{name}.{version}.bak")
            } else {
                format!("{name}.{version}.{suffix}.bak")
            };
            let target = dir.join(filename);
            // A same-directory hard link claims the destination atomically, unlike rename.
            match std::fs::hard_link(&source, &target) {
                Ok(()) => {
                    std::fs::remove_file(&source)?;
                    backups.push(target);
                    break;
                }
                Err(error) if error.kind() == ErrorKind::AlreadyExists => continue,
                Err(error) => return Err(error),
            }
        }
    }
    Ok(backups)
}

pub fn walkdir(dir: &Path) -> impl Iterator<Item = PathBuf> {
    let mut paths = Vec::new();
    for entry in std::fs::read_dir(dir).expect("dir not found") {
        let Ok(entry) = entry else {
            continue;
        };
        let ftype = entry.file_type().unwrap();
        if ftype.is_dir() {
            paths.extend(walkdir(&entry.path()));
        } else if ftype.is_file() {
            paths.push(entry.path());
        }
    }
    paths.into_iter()
}

pub trait Encoder {
    const EXTENSION: &'static str;

    fn encode(x: &impl Serialize) -> Result<Vec<u8>>;

    fn decode<T: DeserializeOwned>(x: &[u8]) -> Result<T>;

    fn encode_writer(x: &impl Serialize, mut w: impl Write) -> Result<()> {
        let buf = Self::encode(x)?;
        w.write_all(&buf)
    }

    fn decode_reader<T: DeserializeOwned>(mut r: impl Read) -> Result<T> {
        let mut buf = vec![];
        r.read_to_end(&mut buf)?;
        Self::decode(&buf)
    }

    fn filename(name: &str) -> PathBuf {
        save_dir().join(format!("{}.{}", name, Self::EXTENSION))
    }

    fn load_reader(name: &str) -> Result<BufReader<File>> {
        let file = File::open(Self::filename(name))?;
        Ok(BufReader::new(file))
    }

    fn save(x: &impl Serialize, name: &str) -> Option<()> {
        Self::save_silent(x, name)?;
        log::info!("successfully saved {}", name);
        Some(())
    }

    fn save_silent(x: &impl Serialize, name: &str) -> Option<()> {
        Self::try_save(x, name)
            .map_err(|error| log::error!("failed saving {}: {}", name, error))
            .ok()
    }

    /// Encode and atomically replace the file without directory syncing or logging.
    fn try_save(x: &impl Serialize, name: &str) -> std::result::Result<(), AtomicWriteError> {
        save_encoded::<Self>(x, name, Durability::RenameOnly)
    }

    /// Encode, atomically replace, and sync the file for this encoder and name.
    fn save_atomic(x: &impl Serialize, name: &str) -> std::result::Result<(), AtomicWriteError> {
        save_encoded::<Self>(x, name, Durability::Durable)
    }

    fn load<T: DeserializeOwned>(name: &str) -> Result<T> {
        Self::decode_reader(Self::load_reader(name)?)
            .map_err(|err| {
                io::Error::new(
                    ErrorKind::Other,
                    format!("failed deserializing {}: {}", name, err),
                )
            })
            .map(|x| {
                log::info!("successfully loaded {}", name);
                x
            })
    }
}

fn save_encoded<E: Encoder + ?Sized>(
    x: &impl Serialize,
    name: &str,
    durability: Durability,
) -> std::result::Result<(), AtomicWriteError> {
    write_staged(&E::filename(name), durability, |file| {
        let mut writer = BufWriter::new(file);
        E::encode_writer(x, &mut writer)?;
        writer.flush()
    })
}

pub struct Bincode;

use ::bincode::{DefaultOptions, Options};

/// Map-derived limits are scoped to one snapshot and inherited by its resource loaders.
#[derive(Clone, Copy, Default)]
pub struct DecodeLimits {
    pub input_bytes: usize,
    pub buildings: usize,
    pub humans: usize,
    pub roads: usize,
    pub lanes: usize,
    pub parking_spots: usize,
    pub incidents: usize,
}

thread_local! {
    static SNAPSHOT_LIMITS: std::cell::Cell<DecodeLimits> =
        const { std::cell::Cell::new(DecodeLimits {
            input_bytes: 0, buildings: 0, humans: 0, roads: 0, lanes: 0, parking_spots: 0, incidents: 0,
        }) };
}

impl DecodeLimits {
    pub fn current() -> Self {
        SNAPSHOT_LIMITS.get()
    }

    pub fn scope<T>(self, decode: impl FnOnce() -> T) -> T {
        struct Reset(DecodeLimits);
        impl Drop for Reset {
            fn drop(&mut self) {
                SNAPSHOT_LIMITS.set(self.0);
            }
        }
        let _reset = Reset(SNAPSHOT_LIMITS.replace(self));
        decode()
    }
}

mod bounded {
    use serde::de::{
        self, DeserializeSeed, EnumAccess, MapAccess, SeqAccess, VariantAccess, Visitor,
    };
    use std::{cell::Cell, io, marker::PhantomData};

    /// Share a byte counter between the slice reader and the collection visitors.
    pub(super) struct Slice<'a, 'de> {
        pub(super) bytes: &'a Cell<&'de [u8]>,
    }

    impl<'de> Slice<'_, 'de> {
        fn read_slice(&self, len: usize) -> io::Result<&'de [u8]> {
            let (value, rest) = self
                .bytes
                .get()
                .split_at_checked(len)
                .ok_or(io::ErrorKind::UnexpectedEof)?;
            self.bytes.set(rest);
            Ok(value)
        }
    }

    impl io::Read for Slice<'_, '_> {
        fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
            let len = buf.len().min(self.bytes.get().len());
            buf[..len].copy_from_slice(self.read_slice(len)?);
            Ok(len)
        }

        fn read_exact(&mut self, buf: &mut [u8]) -> io::Result<()> {
            buf.copy_from_slice(self.read_slice(buf.len())?);
            Ok(())
        }
    }

    impl<'de> bincode::BincodeRead<'de> for Slice<'_, 'de> {
        fn forward_read_str<V: Visitor<'de>>(
            &mut self,
            len: usize,
            visitor: V,
        ) -> bincode::Result<V::Value> {
            let bytes = self.read_slice(len)?;
            let str =
                std::str::from_utf8(bytes).map_err(bincode::ErrorKind::InvalidUtf8Encoding)?;
            visitor.visit_borrowed_str(str)
        }

        fn forward_read_bytes<V: Visitor<'de>>(
            &mut self,
            len: usize,
            visitor: V,
        ) -> bincode::Result<V::Value> {
            visitor.visit_borrowed_bytes(self.read_slice(len)?)
        }

        fn get_byte_buffer(&mut self, len: usize) -> bincode::Result<Vec<u8>> {
            Ok(self.read_slice(len)?.to_vec())
        }
    }

    pub(super) struct Budget<'a, 'de> {
        pub(super) bytes: &'a Cell<&'de [u8]>,
        pub(super) elements: Cell<usize>,
    }

    impl Budget<'_, '_> {
        fn reserve<E: de::Error>(&self, count: Option<usize>) -> Result<(), E> {
            let count = count.ok_or_else(|| E::custom("missing snapshot collection length"))?;
            // Each element in the supported wire types consumes at least one byte.
            if count > self.bytes.get().len() {
                return Err(E::custom(
                    "snapshot collection length exceeds remaining input",
                ));
            }
            self.elements.set(
                self.elements
                    .get()
                    .checked_sub(count)
                    .ok_or_else(|| E::custom("snapshot element budget exhausted"))?,
            );
            Ok(())
        }
    }

    pub(super) struct Seed<'a, 'de, T> {
        pub(super) budget: &'a Budget<'a, 'de>,
        pub(super) seed: T,
    }

    impl<'de, T: DeserializeSeed<'de>> DeserializeSeed<'de> for Seed<'_, 'de, T> {
        type Value = T::Value;
        fn deserialize<D: de::Deserializer<'de>>(
            self,
            deserializer: D,
        ) -> Result<Self::Value, D::Error> {
            self.seed.deserialize(Bounded {
                inner: deserializer,
                budget: self.budget,
            })
        }
    }

    pub(super) fn seed<T>() -> PhantomData<T> {
        PhantomData
    }

    struct Bounded<'a, 'de, D> {
        inner: D,
        budget: &'a Budget<'a, 'de>,
    }

    struct WrappedVisitor<'a, 'de, V> {
        visitor: V,
        budget: &'a Budget<'a, 'de>,
        collection: bool,
    }

    impl<'a, 'de, D> Bounded<'a, 'de, D> {
        fn wrap<V>(&self, visitor: V, collection: bool) -> WrappedVisitor<'a, 'de, V> {
            WrappedVisitor {
                visitor,
                budget: self.budget,
                collection,
            }
        }
    }

    macro_rules! forward {
        ($($method:ident $(($($argument:ident: $ty:ty),*))?),+ $(,)?) => {$(
            fn $method<V: Visitor<'de>>(self, $($($argument: $ty,)*)? visitor: V) -> Result<V::Value, D::Error> {
                self.inner.$method($($($argument,)*)? visitor)
            }
        )+};
    }

    macro_rules! wrap {
        ($collection:literal; $($method:ident $(($($argument:ident: $ty:ty),*))?),+ $(,)?) => {$(
            fn $method<V: Visitor<'de>>(self, $($($argument: $ty,)*)? visitor: V) -> Result<V::Value, D::Error> {
                let visitor = self.wrap(visitor, $collection);
                self.inner.$method($($($argument,)*)? visitor)
            }
        )+};
    }

    impl<'de, D: de::Deserializer<'de>> de::Deserializer<'de> for Bounded<'_, 'de, D> {
        type Error = D::Error;

        forward!(
            deserialize_bool, deserialize_i8, deserialize_i16, deserialize_i32, deserialize_i64,
            deserialize_i128, deserialize_u8, deserialize_u16, deserialize_u32, deserialize_u64,
            deserialize_u128, deserialize_f32, deserialize_f64, deserialize_char, deserialize_str,
            deserialize_string, deserialize_bytes, deserialize_byte_buf, deserialize_unit,
            deserialize_unit_struct(name: &'static str), deserialize_identifier, deserialize_ignored_any,
        );

        wrap!(
            false;
            deserialize_any, deserialize_option,
            deserialize_newtype_struct(name: &'static str),
            deserialize_tuple(len: usize),
            deserialize_tuple_struct(name: &'static str, len: usize),
            deserialize_struct(name: &'static str, fields: &'static [&'static str]),
            deserialize_enum(name: &'static str, variants: &'static [&'static str]),
        );
        wrap!(true; deserialize_seq, deserialize_map);

        fn is_human_readable(&self) -> bool {
            self.inner.is_human_readable()
        }
    }

    impl<'de, V: Visitor<'de>> Visitor<'de> for WrappedVisitor<'_, 'de, V> {
        type Value = V::Value;
        fn expecting(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            self.visitor.expecting(f)
        }
        fn visit_none<E: de::Error>(self) -> Result<Self::Value, E> {
            self.visitor.visit_none()
        }
        fn visit_some<D: de::Deserializer<'de>>(self, inner: D) -> Result<Self::Value, D::Error> {
            self.visitor.visit_some(Bounded {
                inner,
                budget: self.budget,
            })
        }
        fn visit_newtype_struct<D: de::Deserializer<'de>>(
            self,
            inner: D,
        ) -> Result<Self::Value, D::Error> {
            self.visitor.visit_newtype_struct(Bounded {
                inner,
                budget: self.budget,
            })
        }
        fn visit_seq<A: SeqAccess<'de>>(self, seq: A) -> Result<Self::Value, A::Error> {
            if self.collection {
                self.budget.reserve(seq.size_hint())?;
            }
            self.visitor.visit_seq(Bounded {
                inner: seq,
                budget: self.budget,
            })
        }
        fn visit_map<A: MapAccess<'de>>(self, map: A) -> Result<Self::Value, A::Error> {
            self.budget.reserve(map.size_hint())?;
            self.visitor.visit_map(Bounded {
                inner: map,
                budget: self.budget,
            })
        }
        fn visit_enum<A: EnumAccess<'de>>(self, variant: A) -> Result<Self::Value, A::Error> {
            self.visitor.visit_enum(Bounded {
                inner: variant,
                budget: self.budget,
            })
        }
    }

    impl<'de, A: SeqAccess<'de>> SeqAccess<'de> for Bounded<'_, 'de, A> {
        type Error = A::Error;
        fn next_element_seed<T: DeserializeSeed<'de>>(
            &mut self,
            seed: T,
        ) -> Result<Option<T::Value>, A::Error> {
            self.inner.next_element_seed(Seed {
                seed,
                budget: self.budget,
            })
        }
        fn size_hint(&self) -> Option<usize> {
            self.inner.size_hint().map(|count| count.min(4096))
        }
    }

    impl<'de, A: MapAccess<'de>> MapAccess<'de> for Bounded<'_, 'de, A> {
        type Error = A::Error;
        fn next_key_seed<T: DeserializeSeed<'de>>(
            &mut self,
            seed: T,
        ) -> Result<Option<T::Value>, A::Error> {
            self.inner.next_key_seed(Seed {
                seed,
                budget: self.budget,
            })
        }
        fn next_value_seed<T: DeserializeSeed<'de>>(
            &mut self,
            seed: T,
        ) -> Result<T::Value, A::Error> {
            self.inner.next_value_seed(Seed {
                seed,
                budget: self.budget,
            })
        }
        fn size_hint(&self) -> Option<usize> {
            self.inner.size_hint().map(|count| count.min(4096))
        }
    }

    impl<'a, 'de, A: EnumAccess<'de>> EnumAccess<'de> for Bounded<'a, 'de, A> {
        type Error = A::Error;
        type Variant = Bounded<'a, 'de, A::Variant>;
        fn variant_seed<T: DeserializeSeed<'de>>(
            self,
            seed: T,
        ) -> Result<(T::Value, Self::Variant), A::Error> {
            let (tag, inner) = self.inner.variant_seed(seed)?;
            Ok((
                tag,
                Bounded {
                    inner,
                    budget: self.budget,
                },
            ))
        }
    }

    impl<'de, A: VariantAccess<'de>> VariantAccess<'de> for Bounded<'_, 'de, A> {
        type Error = A::Error;
        fn unit_variant(self) -> Result<(), A::Error> {
            self.inner.unit_variant()
        }
        fn newtype_variant_seed<T: DeserializeSeed<'de>>(
            self,
            seed: T,
        ) -> Result<T::Value, A::Error> {
            self.inner.newtype_variant_seed(Seed {
                seed,
                budget: self.budget,
            })
        }
        fn tuple_variant<V: Visitor<'de>>(
            self,
            len: usize,
            visitor: V,
        ) -> Result<V::Value, A::Error> {
            let visitor = self.wrap(visitor, false);
            self.inner.tuple_variant(len, visitor)
        }
        fn struct_variant<V: Visitor<'de>>(
            self,
            fields: &'static [&'static str],
            visitor: V,
        ) -> Result<V::Value, A::Error> {
            let visitor = self.wrap(visitor, false);
            self.inner.struct_variant(fields, visitor)
        }
    }
}

impl Bincode {
    /// Decode this snapshot payload from bounded slices without reading past their end.
    pub fn decode_bounded<T: DeserializeOwned>(bytes: &[u8]) -> Result<T> {
        let mut remaining = bytes;
        let result = Self::decode_bounded_prefix(&mut remaining)?;
        if !remaining.is_empty() {
            return Err(io::Error::new(
                ErrorKind::InvalidData,
                "trailing snapshot bytes",
            ));
        }
        Ok(result)
    }

    /// The fire fleet has a legacy resource prefix followed by an optional route trailer.
    pub fn decode_bounded_prefix<T: DeserializeOwned>(bytes: &mut &[u8]) -> Result<T> {
        let remaining = std::cell::Cell::new(*bytes);
        let budget = bounded::Budget {
            bytes: &remaining,
            elements: std::cell::Cell::new(bytes.len()),
        };
        let seed = bounded::Seed {
            budget: &budget,
            seed: bounded::seed::<T>(),
        };
        let limits = DecodeLimits {
            input_bytes: bytes.len(),
            ..DecodeLimits::current()
        };
        let result = limits.scope(|| {
            DefaultOptions::new()
                .deserialize_from_custom_seed(seed, bounded::Slice { bytes: &remaining })
                .map_err(io::Error::other)
        })?;
        *bytes = remaining.get();
        Ok(result)
    }

    pub fn encoded_size(x: &impl Serialize) -> Result<usize> {
        DefaultOptions::new()
            .serialized_size(x)
            .map_err(io::Error::other)?
            .try_into()
            .map_err(io::Error::other)
    }

    /// Decode a leading value from a slice, leaving subsequent fields unread.
    pub fn decode_prefix<T: DeserializeOwned>(bytes: &[u8]) -> Result<T> {
        DefaultOptions::new()
            .allow_trailing_bytes()
            .deserialize(bytes)
            .map_err(|error| io::Error::new(ErrorKind::Other, error))
    }
}

impl Encoder for Bincode {
    const EXTENSION: &'static str = "bc";

    fn encode(x: &impl Serialize) -> Result<Vec<u8>> {
        let mut v = Vec::with_capacity(4096);
        DefaultOptions::new()
            .serialize_into(&mut v, x)
            .map_err(|x| std::io::Error::new(ErrorKind::Other, x))?;
        Ok(v)
    }

    fn decode<T: DeserializeOwned>(x: &[u8]) -> Result<T> {
        DefaultOptions::new()
            .deserialize(x)
            .map_err(|x| std::io::Error::new(ErrorKind::Other, x))
    }

    fn encode_writer(x: &impl Serialize, w: impl Write) -> Result<()> {
        DefaultOptions::new()
            .serialize_into(w, x)
            .map_err(|error| match *error {
                bincode::ErrorKind::Io(error) => error,
                _ => io::Error::other(error),
            })
    }

    fn decode_reader<T: DeserializeOwned>(r: impl Read) -> Result<T> {
        DefaultOptions::new()
            .deserialize_from(r)
            .map_err(|x| std::io::Error::new(ErrorKind::Other, x))
    }
}

/// Command compatibility is versioned separately from the snapshot schema.
pub const COMMAND_PROTOCOL_REVISION: &str = "commands.10";

pub struct CompressedBincode;

impl CompressedBincode {
    /// Compress an already serialized Bincode payload with the save format's zlib settings.
    pub fn compress(bytes: &[u8]) -> Vec<u8> {
        // Higher levels take much longer for only slightly smaller saves.
        miniz_oxide::deflate::compress_to_vec_zlib(bytes, 1)
    }

    /// Decompress a payload so callers can inspect its Bincode prefix before decoding it.
    pub fn decompress(bytes: &[u8]) -> Result<Vec<u8>> {
        miniz_oxide::inflate::decompress_to_vec_zlib(bytes)
            .map_err(|_| std::io::Error::new(ErrorKind::Other, "could not decode zipped file"))
    }

    pub fn decode_limited<T: DeserializeOwned>(bytes: &[u8], max_decoded: usize) -> Result<T> {
        let plain = miniz_oxide::inflate::decompress_to_vec_zlib_with_limit(bytes, max_decoded)
            .map_err(|_| {
                io::Error::new(
                    ErrorKind::InvalidData,
                    "compressed payload exceeds its limit or is invalid",
                )
            })?;
        Bincode::decode(&plain)
    }
}

impl Encoder for CompressedBincode {
    const EXTENSION: &'static str = "zip";

    fn encode(x: &impl Serialize) -> Result<Vec<u8>> {
        Ok(Self::compress(&Bincode::encode(x)?))
    }

    fn decode<T: DeserializeOwned>(x: &[u8]) -> Result<T> {
        Bincode::decode(&Self::decompress(x)?)
    }
}

pub struct JSON;

impl Encoder for JSON {
    const EXTENSION: &'static str = "json";

    fn encode(x: &impl Serialize) -> Result<Vec<u8>> {
        serde_json::to_vec(x).map_err(Into::into)
    }

    fn decode<T: DeserializeOwned>(x: &[u8]) -> Result<T> {
        serde_json::from_slice(x).map_err(Into::into)
    }
    fn encode_writer(x: &impl Serialize, w: impl Write) -> Result<()> {
        serde_json::to_writer(w, x).map_err(Into::into)
    }

    fn decode_reader<T: DeserializeOwned>(r: impl Read) -> Result<T> {
        serde_json::from_reader(r).map_err(Into::into)
    }
}

pub struct JSONPretty;

impl Encoder for JSONPretty {
    const EXTENSION: &'static str = "json";

    fn encode(x: &impl Serialize) -> Result<Vec<u8>> {
        serde_json::to_vec_pretty(x).map_err(Into::into)
    }

    fn decode<T: DeserializeOwned>(x: &[u8]) -> Result<T> {
        serde_json::from_slice(x).map_err(Into::into)
    }

    fn encode_writer(x: &impl Serialize, w: impl Write) -> Result<()> {
        serde_json::to_writer_pretty(w, x).map_err(Into::into)
    }

    fn decode_reader<T: DeserializeOwned>(r: impl Read) -> Result<T> {
        serde_json::from_reader(r).map_err(Into::into)
    }
}

pub fn load_raw(p: impl AsRef<Path>) -> Result<Vec<u8>> {
    std::fs::read(p)
}

pub fn load_string(p: impl AsRef<Path>) -> Result<String> {
    std::fs::read_to_string(p)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn save_dir_routes_world_settings_and_replay() {
        let root = std::env::temp_dir().join(format!(
            "egr-save-dir-test-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        set_save_dir(root.clone()).unwrap();

        for name in ["settings", "world_replay"] {
            assert_eq!(JSON::filename(name), root.join(format!("{name}.json")));
            JSONPretty::save_silent(&42, name).unwrap();
            assert_eq!(JSON::load::<i32>(name).unwrap(), 42);
        }
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            let settings = JSON::filename("settings");
            let default_mode = File::create(root.join("mode-check"))
                .unwrap()
                .metadata()
                .unwrap()
                .permissions()
                .mode();
            assert_eq!(
                std::fs::metadata(&settings).unwrap().permissions().mode(),
                default_mode
            );
            std::fs::set_permissions(&settings, std::fs::Permissions::from_mode(0o600)).unwrap();
            JSON::save_silent(&43, "settings").unwrap();
            assert_eq!(
                std::fs::metadata(settings).unwrap().permissions().mode() & 0o777,
                0o600
            );
        }
        CompressedBincode::save_silent(&43, "world").unwrap();
        assert_eq!(CompressedBincode::load::<i32>("world").unwrap(), 43);
        std::fs::remove_dir_all(root).unwrap();
    }
}

#[cfg(test)]
mod backup_tests {
    use super::*;

    #[test]
    fn backup_preserves_save_family_and_existing_backups() {
        let dir = std::env::temp_dir().join(format!(
            "egr-save-backup-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        std::fs::create_dir(&dir).unwrap();
        for (name, bytes) in [
            ("world.bc", "legacy"),
            ("world.zip", "current"),
            ("world_replay.json", "replay"),
            ("world_replay.zip", "compressed replay"),
            ("world.zip.0.6.1.bak", "earlier backup"),
            ("settings.json", "settings"),
            ("world2.zip", "other world"),
            ("world-notes.txt", "notes"),
        ] {
            std::fs::write(dir.join(name), bytes).unwrap();
        }

        let backups = backup_save_files_in(&dir, "world", Some("0.6.1")).unwrap();
        for (name, bytes) in [("world2.zip", "other world"), ("world-notes.txt", "notes")] {
            assert_eq!(std::fs::read_to_string(dir.join(name)).unwrap(), bytes);
        }
        assert_eq!(backups.len(), 4);
        for (name, bytes) in [
            ("world.bc.0.6.1.bak", "legacy"),
            ("world.zip.0.6.1.1.bak", "current"),
            ("world_replay.json.0.6.1.bak", "replay"),
            ("world_replay.zip.0.6.1.bak", "compressed replay"),
            ("world.zip.0.6.1.bak", "earlier backup"),
            ("settings.json", "settings"),
        ] {
            assert_eq!(std::fs::read_to_string(dir.join(name)).unwrap(), bytes);
        }
        for name in [
            "world.bc",
            "world.zip",
            "world_replay.json",
            "world_replay.zip",
        ] {
            assert!(!dir.join(name).exists());
        }

        std::fs::write(dir.join("world.zip"), "unreadable").unwrap();
        backup_save_files_in(&dir, "world", None).unwrap();
        assert_eq!(
            std::fs::read_to_string(dir.join("world.zip.unknown.bak")).unwrap(),
            "unreadable"
        );
        std::fs::remove_dir_all(dir).unwrap();
    }
}
