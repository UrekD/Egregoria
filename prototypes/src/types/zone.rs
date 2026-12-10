use crate::{get_lua, get_lua_opt, LuaVec2, Money};
use mlua::{FromLua, Lua, Table, Value};

#[derive(Debug, Clone, serde::Serialize)]
pub struct Zone {
    pub floor: String,
    pub filler: String,
    /// The price for each "production unit"
    pub price_per_area: Money,
    /// Whether the zone filler positions should be randomized
    pub randomize_filler: bool,
    /// Lattice step of the filler instances as (principal axis, secondary axis)
    /// metres; `None` keeps the default 4 m lattice.
    pub filler_step: Option<[f32; 2]>,
}

impl<'lua> FromLua<'lua> for Zone {
    fn from_lua(value: Value<'lua>, lua: &'lua Lua) -> mlua::Result<Self> {
        let table: Table = FromLua::from_lua(value, lua)?;
        let step: Option<LuaVec2> = get_lua_opt(&table, "filler_step")?;
        let filler_step = step
            .map(|step| [step.0.x, step.0.y])
            .filter(|[principal, secondary]| {
                principal.is_finite()
                    && secondary.is_finite()
                    && *principal > 0.0
                    && *secondary > 0.0
            });
        Ok(Self {
            floor: get_lua(&table, "floor")?,
            filler: get_lua(&table, "filler")?,
            price_per_area: get_lua(&table, "price_per_area").unwrap_or(Money::new_bucks(100)),
            randomize_filler: get_lua(&table, "randomize_filler").unwrap_or(false),
            filler_step,
        })
    }
}
