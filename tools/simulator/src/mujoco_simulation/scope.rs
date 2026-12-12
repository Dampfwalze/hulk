use bevy::{
    asset::{AsAssetId, AssetId},
    prelude::*,
};

use super::{identification::Required, spec::MujocoSpec};

/// Separator inserted between scope key segments in compiled MuJoCo names.
pub const SCOPE_SEPARATOR: &str = "__";

pub(super) fn plugin(app: &mut App) {
    app.register_type::<MujocoInstanceKey>()
        .register_type::<MujocoInstance>()
        .register_type::<MujocoPrivateSpec>()
        .register_type::<MujocoMount>()
        .register_type::<MujocoScope>()
        .register_type::<MujocoItemScope>()
        .register_type::<MujocoAssemblyError>();
}

/// Declares a named lexical scope beneath a [`super::MujocoSimulation`].
///
/// Can be used alone (for an empty or observer-populated scope) or paired with
/// [`MujocoInstance`] to attach a reusable [`MujocoSpec`] template. Keys must
/// be unique among siblings within the same enclosing scope.
#[derive(Component, Reflect, Debug, Clone, PartialEq, Eq, Hash)]
#[reflect(Component)]
pub struct MujocoInstanceKey(String);

impl MujocoInstanceKey {
    pub fn new(key: impl Into<String>) -> Result<Self> {
        let key = key.into();
        if key.is_empty() {
            return Err("MuJoCo instance key must not be empty".into());
        }
        if key.contains('\0') {
            return Err("MuJoCo instance key must not contain NUL bytes".into());
        }
        if key.contains(SCOPE_SEPARATOR) {
            return Err(format!(
                "MuJoCo instance key must not contain the reserved separator '{SCOPE_SEPARATOR}'"
            )
            .into());
        }
        Ok(Self(key))
    }

    pub fn as_str(&self) -> &str {
        &self.0
    }
}

/// Attaches a reusable [`MujocoSpec`] template into the enclosing simulation
/// under this entity's [`MujocoInstanceKey`].
#[derive(Component, Reflect, Deref, DerefMut, Clone)]
#[reflect(Component, from_reflect = false)]
#[require(MujocoInstanceKey = Required)]
pub struct MujocoInstance(pub Handle<MujocoSpec>);

impl AsAssetId for MujocoInstance {
    type Asset = MujocoSpec;

    fn as_asset_id(&self) -> AssetId<MujocoSpec> {
        self.0.id()
    }
}

/// Per-scope private [`MujocoSpec`] handle overriding the shared template
/// (created lazily on first instance/scope edit).
///
/// Dropping this component or despawning the entity drops the handle, which
/// automatically removes the private `MjSpec` from [`super::MjSpecStore`].
#[derive(Component, Reflect, Deref, DerefMut, Clone)]
#[reflect(Component, from_reflect = false)]
pub struct MujocoPrivateSpec(pub Handle<MujocoSpec>);

impl AsAssetId for MujocoPrivateSpec {
    type Asset = MujocoSpec;

    fn as_asset_id(&self) -> AssetId<MujocoSpec> {
        self.0.id()
    }
}

/// Controls which physical MuJoCo body a child scope is mounted onto during
/// assembly.
#[derive(Component, Reflect, Debug, Clone, PartialEq, Eq, Default)]
#[reflect(Component)]
pub enum MujocoMount {
    /// Mount on the nearest enclosing `MujocoBody` ancestor if present;
    /// otherwise inherit the enclosing scope's physical mount (or `world`).
    #[default]
    Inherit,
    /// Mount directly on the simulation's `world` body (required for top-level
    /// free-joint bodies such as walking robots whose logical Bevy parent is
    /// another entity).
    World,
    /// Mount on a named body defined inside the enclosing scope. Works even on
    /// initial spawn before reconciled `MujocoBody` entities exist.
    LocalBody(String),
}

impl MujocoMount {
    pub fn local_body(name: impl Into<String>) -> Self {
        Self::LocalBody(name.into())
    }
}

/// Resolved runtime scope published by reconciliation on the simulation root
/// and on every attached child scope entity.
///
/// Absent while a newly spawned or still-loading scope is pending assembly.
#[derive(Component, Reflect, Debug, Clone, PartialEq, Eq)]
#[reflect(Component)]
pub struct MujocoScope {
    /// The owning [`super::MujocoSimulation`] root entity.
    pub root: Entity,
    /// Parent scope entity (`None` on the simulation root itself).
    pub enclosing: Option<Entity>,
    /// Full compiled name prefix (`""` on root, `"home__"` on a top-level child,
    /// `"field__home__"` on a nested child).
    pub prefix: String,
    /// Resolved physical `MujocoBody` entity this scope is mounted on (`None` on
    /// the simulation root).
    pub mount_body: Option<Entity>,
}

/// Records which scope entity a reconciled MuJoCo item originated from.
///
/// Essential for assets (`Mesh`, `Material`, `Texture`) whose Bevy `ChildOf` is
/// the simulation root rather than the originating instance entity.
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[reflect(Component)]
pub struct MujocoItemScope(pub Entity);

/// The last assembly attempt for this simulation failed (for example due to a
/// duplicate sibling key, invalid mount body, or MuJoCo attach error).
#[derive(Component, Reflect, Debug, Clone, PartialEq, Eq)]
#[reflect(Component)]
#[component(immutable, storage = "SparseSet")]
pub struct MujocoAssemblyError {
    pub error: String,
}

/// Fired on a simulation root after its [`MujocoAssemblyError`] is available.
#[derive(EntityEvent, Debug)]
pub struct MujocoAssemblyFailed {
    pub entity: Entity,
    pub error: BevyError,
}
