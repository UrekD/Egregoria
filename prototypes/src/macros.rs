#[macro_export]
macro_rules! gen_prototypes {
    ($(mod $name:ident : $id:ident = $t:ty $(=> $parent_id:ident)?,)+) => {
        $(
            mod $name; pub use $name::*;
        )+

        $(
            $crate::prototype_id!($id => $t);
        )+

        $(
            $(
            impl From<$parent_id> for $id {
                fn from(v: $parent_id) -> Self {
                    Self(v.0)
                }
            }

            impl From<$id> for $parent_id {
                fn from(v: $id) -> Self {
                    Self(v.0)
                }
            }
            )?
        )+

        #[derive(Default)]
        pub(crate) struct Orderings {
            $(
                pub(crate) $name: Vec<$id>,
            )+
        }

        #[derive(Default)]
        pub struct Prototypes {
            $(
                pub(crate) $name: common::TransparentMap<$id, $t>,
            )+
            pub(crate) orderings: Orderings,
            pub(crate) fingerprint: u64,
            pub(crate) fire_fingerprint: u64,
            pub(crate) pre_fire_fingerprint: u64,
            pub(crate) pre_parking_fingerprint: u64,
            pub(crate) pathpark_fingerprint: u64,
            pub(crate) pre_passenger_fingerprint: u64,
            pub(crate) pre_tram_fingerprint: u64,
            pub(crate) pre_solar_fingerprint: Option<u64>,
            declared_types: std::collections::BTreeMap<String, &'static str>,
            conflicting_declarations: std::collections::BTreeSet<String>,
        }

        $(
        impl $crate::ConcretePrototype for $t {
            fn ordering(prototypes: &Prototypes) -> &[Self::ID] {
                &prototypes.orderings.$name
            }

            #[inline]
            fn storage(prototypes: &Prototypes) -> &common::TransparentMap<Self::ID, Self> {
                &prototypes.$name
            }

            fn storage_mut(prototypes: &mut Prototypes) -> &mut common::TransparentMap<Self::ID, Self> {
                &mut prototypes.$name
            }
        }

        impl $t {
            #[inline]
            pub fn iter() -> impl Iterator<Item = &'static Self> {
                $crate::prototypes_iter::<Self>()
            }
            #[inline]
            pub fn iter_ids() -> impl Iterator<Item = $id> {
                $crate::prototypes_iter_ids::<Self>()
            }
        }
        )+

        impl Prototypes {
            pub(crate) fn has_conflicting_declarations(&self, name: &str) -> bool {
                self.conflicting_declarations.contains(name)
            }

            pub(crate) fn print_stats(&self) {
                $(
                    if <$t as $crate::ConcretePrototype>::storage(self).is_empty() {
                        log::warn!("no {} loaded", <$t as $crate::Prototype>::NAME);
                    } else {
                        log::info!("loaded {} {}", <$t as $crate::ConcretePrototype>::storage(self).len(), <$t as $crate::Prototype>::NAME);
                    }
                )+
            }

            #[allow(deprecated)] // Fixed SipHash-2-4 keys and byte-oriented input.
            fn fingerprint_prefix(&self) -> std::io::Result<std::hash::SipHasher> {
                use common::saveload::{Bincode, Encoder};
                use std::hash::Hasher;

                // The tuple fixes the prototype kind order and the BTreeMaps fix the
                // order within each kind. Serialize the effective Rust fields, including
                // inherited fields and defaults, once Lua parsing has finished.
                let encoded = Bincode::encode(&(
                    $(
                        self.$name.iter().collect::<std::collections::BTreeMap<_, _>>(),
                    )+
                ))?;
                let mut hash = std::hash::SipHasher::new_with_keys(0, 0);
                hash.write(&encoded);
                Ok(hash)
            }

            fn hash_passenger_stock(&self, hash: &mut impl std::hash::Hasher) -> std::io::Result<()> {
                use common::saveload::{Bincode, Encoder};
                let passenger = self.rolling_stock.iter().map(|(id, stock)| {
                    (id, (stock.passenger_seats, stock.passenger_upkeep_per_day))
                }).collect::<std::collections::BTreeMap<_, _>>();
                hash.write(&Bincode::encode(&passenger)?);
                Ok(())
            }

            pub(crate) fn legacy_fingerprints(&self) -> std::io::Result<(u64, u64, u64)> {
                use common::saveload::{Bincode, Encoder};
                use std::hash::Hasher;

                let mut hash = self.fingerprint_prefix()?;
                let without_fire = hash.finish();
                // This was the positional fire-station encoding through v0.15.1.
                let fire = self.service.iter().filter_map(|(id, service)| {
                    service.fire.map(|spec| (*id, (
                        spec.ignition_hourly_denominator,
                        spec.bays,
                        spec.crew_per_trip,
                        spec.shift_count,
                        spec.max_response_m,
                    )))
                }).collect::<std::collections::BTreeMap<_, _>>();
                hash.write(&Bincode::encode(&fire)?);
                let with_fire = hash.finish();
                self.hash_passenger_stock(&mut hash)?;
                Ok((without_fire, with_fire, hash.finish()))
            }

            pub(crate) fn compute_fingerprint(&self) -> std::io::Result<u64> {
                use common::saveload::{Bincode, Encoder};
                use std::hash::Hasher;

                let mut hash = self.fingerprint_prefix()?;
                let fire = self.service.iter()
                    .filter_map(|(id, service)| service.fire.map(|spec| (*id, spec)))
                    .collect::<std::collections::BTreeMap<_, _>>();
                hash.write(&Bincode::encode(&fire)?);
                self.hash_passenger_stock(&mut hash)?;
                let new_services = self.service.iter()
                    .filter(|(_, service)| service.waste.is_some() || service.care.is_some() || service.patrol.is_some())
                    .map(|(id, service)| (*id, (service.waste, service.care, service.patrol)))
                    .collect::<std::collections::BTreeMap<_, _>>();
                hash.write(&Bincode::encode(&new_services)?);
                let waste_rates = self.goods_company.iter()
                    .filter_map(|(id, company)| company.waste_per_hour.map(|rate| (*id, rate)))
                    .collect::<std::collections::BTreeMap<_, _>>();
                if !waste_rates.is_empty() {
                    hash.write(&Bincode::encode(&waste_rates)?);
                }
                Ok(hash.finish())
            }

            /// Identifies the pre-P9 effective prototype encoding for stock city imports.
            pub fn pre_fire_fingerprint(&self) -> u64 {
                self.pre_fire_fingerprint
            }

            /// Identifies the PathPark preview registry before P9 was merged.
            pub fn pathpark_fingerprint(&self) -> u64 {
                self.pathpark_fingerprint
            }

            pub(crate) fn compute_orderings(&mut self) {
                self.orderings = Orderings {
                    $(
                        $name: {
                            let mut v = <$t as $crate::ConcretePrototype>::storage(self).keys().copied().collect::<Vec<_>>();
                            v.sort_by_key(|id| {
                                let proto = &self.$name[id];
                                (&proto.order, proto.id)
                            });
                            v
                        },
                    )+
                }
            }

            pub(crate) fn parse_prototype(&mut self, table: mlua::Table) -> Result<(), $crate::PrototypeLoadError> {
                let _type = table.get::<_, String>("type")?;
                let _type_str = _type.as_str();
                match _type_str {
                    $(
                        <$t as $crate::Prototype>::NAME => {
                            let proto: $t = $crate::Prototype::from_lua(&table).map_err(|e| {
                                  $crate::PrototypeLoadError::PrototypeLuaError(_type_str.to_string(), table.get::<_, String>("name").unwrap(), e)
                            })?;

                            // Track Lua declarations, independent of inherited entries in storage.
                            let kind = <$t as $crate::Prototype>::NAME;
                            let previous = *self.declared_types.entry(proto.name.clone()).or_insert(kind);
                            let service = <$crate::ServicePrototype as $crate::Prototype>::NAME;
                            if previous != kind && (previous == service || kind == service) {
                                return Err($crate::PrototypeLoadError::ConflictingServiceName(
                                    proto.name.clone(),
                                    if kind == service { previous } else { kind },
                                ));
                            }

                            if previous != kind {
                                self.conflicting_declarations.insert(proto.name.clone());
                            }

                            <$t as $crate::ConcretePrototype>::insert_parents(&proto, self);

                            if let Some(v) = self.$name.insert((&proto.name).into(), proto) {
                                log::warn!("duplicate {} with name: {}", <$t as $crate::Prototype>::NAME, v.name);
                            }
                        }
                    ),+
                    _ => {
                        if let Ok(s) = table.get::<_, String>("type") {
                            log::warn!("unknown prototype: {}", s)
                        }
                    }
                }

                Ok(())
            }
        }


    };
}

#[macro_export]
macro_rules! prototype_id {
    ($id:ident => $proto:ty) => {
        #[derive(
            Copy, Clone, Hash, PartialEq, Eq, PartialOrd, Ord, serde::Serialize, serde::Deserialize,
        )]
        pub struct $id(pub(crate) u64);

        egui_inspect::debug_inspect_impl!($id);

        impl core::fmt::Debug for $id {
            fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> std::fmt::Result {
                if let Some(v) = $crate::try_prototype_preload(*self) {
                    return write!(f, "{}({:?})", stringify!($id), v.name);
                }
                write!(f, "{}({})", stringify!($id), self.0)
            }
        }

        impl $id {
            #[inline]
            pub fn new(v: &str) -> $id {
                Self(common::hash_u64(v))
            }

            #[inline]
            pub fn prototype(self) -> &'static $proto {
                $crate::prototype(self)
            }

            #[inline]
            pub fn hash(&self) -> u64 {
                self.0
            }
        }

        impl<'a> From<&'a str> for $id {
            fn from(v: &'a str) -> Self {
                Self(common::hash_u64(v))
            }
        }

        impl<'a> From<&'a String> for $id {
            fn from(v: &'a String) -> Self {
                Self(common::hash_u64(&*v))
            }
        }

        impl<'a> mlua::FromLua<'a> for $id {
            fn from_lua(v: mlua::Value<'a>, _: &'a mlua::Lua) -> mlua::Result<Self> {
                match v {
                    mlua::Value::String(s) => {
                        let Ok(v) = s.to_str() else {
                            return Err(mlua::Error::FromLuaConversionError {
                                from: "string",
                                to: stringify!($id),
                                message: Some("expected utf-8 string".into()),
                            });
                        };
                        Ok(Self(common::hash_u64(v)))
                    }
                    _ => Err(mlua::Error::FromLuaConversionError {
                        from: v.type_name(),
                        to: stringify!($id),
                        message: Some("expected string".into()),
                    }),
                }
            }
        }

        impl $crate::PrototypeID for $id {
            type Prototype = $proto;
        }
    };
}
