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

impl Bincode {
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

/// A decoding error in a bounded Bincode resource.
pub type WireError = io::Error;

pub trait WireDecode: Sized {
    fn decode(reader: &mut WireReader<'_>) -> std::result::Result<Self, WireError>;
}

/// Reads Bincode 1 DefaultOptions encodings while tracking the actual bytes
/// remaining before allocating strings or admitting collection entries.
pub struct WireReader<'a> {
    bytes: &'a [u8],
    pos: usize,
}

impl<'a> WireReader<'a> {
    pub fn new(bytes: &'a [u8]) -> Self {
        Self { bytes, pos: 0 }
    }

    pub fn decode<T: WireDecode>(bytes: &'a [u8]) -> Result<T> {
        let mut reader = Self::new(bytes);
        let value = T::decode(&mut reader)?;
        reader.finish()?;
        Ok(value)
    }

    pub fn remaining(&self) -> usize {
        self.bytes.len() - self.pos
    }

    fn take(&mut self, len: usize) -> Result<&'a [u8]> {
        if len > self.remaining() {
            return Err(io::Error::new(
                ErrorKind::UnexpectedEof,
                "truncated wire data",
            ));
        }
        let start = self.pos;
        self.pos += len;
        Ok(&self.bytes[start..self.pos])
    }

    fn array<const N: usize>(&mut self) -> Result<[u8; N]> {
        Ok(self.take(N)?.try_into().unwrap())
    }

    pub fn u8(&mut self) -> Result<u8> {
        Ok(self.array::<1>()?[0])
    }

    pub fn u16(&mut self) -> Result<u16> {
        self.u64()?
            .try_into()
            .map_err(|_| invalid_wire("u16 out of range"))
    }

    pub fn u32(&mut self) -> Result<u32> {
        self.u64()?
            .try_into()
            .map_err(|_| invalid_wire("u32 out of range"))
    }

    pub fn u64(&mut self) -> Result<u64> {
        match self.u8()? {
            small @ 0..=250 => Ok(u64::from(small)),
            251 => Ok(u64::from(u16::from_le_bytes(self.array()?))),
            252 => Ok(u64::from(u32::from_le_bytes(self.array()?))),
            253 => Ok(u64::from_le_bytes(self.array()?)),
            _ => Err(invalid_wire("invalid u64 marker")),
        }
    }

    pub fn i16(&mut self) -> Result<i16> {
        self.i64()?
            .try_into()
            .map_err(|_| invalid_wire("i16 out of range"))
    }

    pub fn i32(&mut self) -> Result<i32> {
        self.i64()?
            .try_into()
            .map_err(|_| invalid_wire("i32 out of range"))
    }

    pub fn i64(&mut self) -> Result<i64> {
        let encoded = self.u64()?;
        Ok((encoded >> 1) as i64 ^ -((encoded & 1) as i64))
    }

    pub fn bool(&mut self) -> Result<bool> {
        match self.u8()? {
            0 => Ok(false),
            1 => Ok(true),
            _ => Err(invalid_wire("invalid bool tag")),
        }
    }

    pub fn f32(&mut self) -> Result<f32> {
        Ok(f32::from_le_bytes(self.array()?))
    }

    pub fn enum_tag(&mut self, variants: u32) -> Result<u32> {
        let tag = self.u32()?;
        if tag >= variants {
            return Err(invalid_wire("invalid enum tag"));
        }
        Ok(tag)
    }

    pub fn option<T>(&mut self, read: impl FnOnce(&mut Self) -> Result<T>) -> Result<Option<T>> {
        if self.bool()? {
            read(self).map(Some)
        } else {
            Ok(None)
        }
    }

    pub fn string(&mut self, max_bytes: usize) -> Result<String> {
        let len = self.seq_len(1)?;
        if len > max_bytes {
            return Err(invalid_wire("wire string exceeds its byte limit"));
        }
        let bytes = self.take(len)?;
        std::str::from_utf8(bytes)
            .map(str::to_owned)
            .map_err(|_| invalid_wire("wire string is not UTF-8"))
    }

    pub fn seq_len(&mut self, min_record_bytes: usize) -> Result<usize> {
        let len =
            usize::try_from(self.u64()?).map_err(|_| invalid_wire("wire length out of range"))?;
        let limit = self
            .remaining()
            .checked_div(min_record_bytes)
            .ok_or_else(|| invalid_wire("zero minimum record size"))?;
        if len > limit {
            return Err(invalid_wire("wire length exceeds remaining bytes"));
        }
        Ok(len)
    }

    pub fn map_entries<K: Ord, V>(
        &mut self,
        min_record_bytes: usize,
        mut read: impl FnMut(&mut Self) -> Result<(K, V)>,
    ) -> Result<std::collections::BTreeMap<K, V>> {
        let len = self.seq_len(min_record_bytes)?;
        let mut entries = std::collections::BTreeMap::new();
        for _ in 0..len {
            let (key, value) = read(self)?;
            if entries
                .last_key_value()
                .is_some_and(|(last, _)| last >= &key)
            {
                return Err(invalid_wire("wire map keys must be strictly ascending"));
            }
            entries.insert(key, value);
        }
        Ok(entries)
    }

    pub fn set_entries<T: Ord>(
        &mut self,
        min_record_bytes: usize,
        mut read: impl FnMut(&mut Self) -> Result<T>,
    ) -> Result<std::collections::BTreeSet<T>> {
        let len = self.seq_len(min_record_bytes)?;
        let mut entries = std::collections::BTreeSet::new();
        for _ in 0..len {
            let value = read(self)?;
            if entries.last().is_some_and(|last| last >= &value) {
                return Err(invalid_wire("wire set keys must be strictly ascending"));
            }
            entries.insert(value);
        }
        Ok(entries)
    }

    pub fn finish(self) -> Result<()> {
        if self.remaining() != 0 {
            return Err(invalid_wire("trailing wire data"));
        }
        Ok(())
    }
}

fn invalid_wire(reason: &'static str) -> WireError {
    io::Error::new(ErrorKind::InvalidData, reason)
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

#[cfg(test)]
mod p10_wire_tests {
    use super::{Bincode, Encoder, WireReader};

    #[test]
    fn p10_wire_scalars_match_bincode() {
        let value = (
            u8::MAX,
            u16::MAX,
            u32::MAX,
            u64::MAX,
            i16::MIN,
            i32::MIN,
            i64::MIN,
            true,
            -0.0_f32,
            "Süd",
        );
        let bytes = Bincode::encode(&value).unwrap();
        let mut reader = WireReader::new(&bytes);
        assert_eq!(reader.remaining(), bytes.len());
        assert_eq!(reader.u8().unwrap(), value.0);
        assert_eq!(reader.u16().unwrap(), value.1);
        assert_eq!(reader.u32().unwrap(), value.2);
        assert_eq!(reader.u64().unwrap(), value.3);
        assert_eq!(reader.i16().unwrap(), value.4);
        assert_eq!(reader.i32().unwrap(), value.5);
        assert_eq!(reader.i64().unwrap(), value.6);
        assert_eq!(reader.bool().unwrap(), value.7);
        assert_eq!(reader.f32().unwrap().to_bits(), value.8.to_bits());
        assert_eq!(reader.string(4).unwrap(), value.9);
        reader.finish().unwrap();
    }

    #[test]
    fn p10_wire_rejects_invalid_scalars_and_lengths() {
        assert!(WireReader::new(&[2]).bool().is_err());
        assert!(WireReader::new(&[2]).enum_tag(2).is_err());
        assert!(WireReader::new(&[254]).u64().is_err());
        assert!(WireReader::new(&[251, 0]).u64().is_err());
        assert!(WireReader::new(&[252, 0, 0, 1, 0]).u16().is_err());
        assert!(WireReader::new(&[1, 0xff]).string(1).is_err());
        assert!(WireReader::new(&[2, b'x', b'y']).string(1).is_err());
        assert!(WireReader::new(&[2, 0, 0, 0]).seq_len(2).is_err());
        assert!(WireReader::new(&[0]).seq_len(0).is_err());
    }
}
