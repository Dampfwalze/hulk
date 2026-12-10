use bevy::{
    asset::{AssetEventSystems, io::AssetSourceId},
    ecs::system::SystemParam,
    platform::{cell::SyncCell, collections::HashMap},
    prelude::*,
};
use mujoco_rs::{
    mujoco_c,
    prelude::*,
    wrappers::{
        mj_editing::{MjsBody, MjsGeom, MjsMaterial, MjsMesh, MjsSite, MjsTexture, SendableSpec},
        traits::ModelTypeMut,
    },
};

use super::{
    MujocoItem,
    assets::{material::MujocoMaterialAsset, mesh::MujocoMeshAsset, texture::MujocoTextureAsset},
    vfs::{MujocoVfs, VfsLease},
    world_items::{body::MujocoBody, geom::MujocoGeom, site::MujocoSite},
};

/// System set in [`PostUpdate`] that moves newly loaded [`MujocoSpec`] payloads
/// into [`MjSpecStore`] and drops removed specs on the main thread.
#[derive(SystemSet, Debug, Clone, PartialEq, Eq, Hash)]
pub struct MujocoSpecSyncSystems;

pub(super) fn plugin(app: &mut App) {
    app.init_asset::<MujocoSpec>()
        .init_non_send::<MjSpecStore>()
        .add_systems(
            PostUpdate,
            sync_spec_store
                .in_set(MujocoSpecSyncSystems)
                .after(AssetEventSystems),
        );
}

bevy::utils::define_atomic_id!(MujocoSpecId);

/// Bevy asset proxy for a MuJoCo specification.
///
/// Metadata (`revision`, `instance_id`, `asset_source`) is readable from any
/// worker thread via `Res<Assets<MujocoSpec>>`. The live [`MjSpec`] itself
/// lives on the main thread inside [`MjSpecStore`] under the same
/// [`AssetId<MujocoSpec>`] / [`Handle<MujocoSpec>`] key.
#[derive(Asset, TypePath)]
pub struct MujocoSpec {
    /// Freshly parsed spec awaiting one-time extraction onto the main thread.
    incoming: SyncCell<Option<SendableSpec>>,
    /// Keeps dependency buffers alive in [`MujocoVfs`] for this asset's lifetime.
    vfs_leases: Vec<VfsLease>,
    /// Bevy reader namespace; the XML directory lives in `spec.modelfiledir`.
    asset_source: AssetSourceId<'static>,

    instance_id: MujocoSpecId,
    revision: usize,
}

impl MujocoSpec {
    pub(crate) fn empty_proxy() -> Self {
        Self {
            incoming: SyncCell::new(None),
            vfs_leases: Vec::new(),
            asset_source: AssetSourceId::Default,
            instance_id: MujocoSpecId::new(),
            revision: 0,
        }
    }

    pub(crate) fn from_sendable(
        spec: SendableSpec,
        vfs_leases: Vec<VfsLease>,
        asset_source: AssetSourceId<'static>,
    ) -> Self {
        Self {
            incoming: SyncCell::new(Some(spec)),
            vfs_leases,
            asset_source,
            instance_id: MujocoSpecId::new(),
            revision: 0,
        }
    }

    pub(crate) fn clone_proxy(&self) -> Self {
        Self {
            incoming: SyncCell::new(None),
            vfs_leases: self.vfs_leases.clone(),
            asset_source: self.asset_source.clone(),
            instance_id: MujocoSpecId::new(),
            revision: 0,
        }
    }

    pub(crate) fn take_incoming(&mut self) -> Option<MjSpec> {
        self.incoming.get().take().map(SendableSpec::take)
    }

    pub(crate) fn bump_revision(&mut self) {
        self.revision += 1;
    }

    pub fn revision(&self) -> usize {
        self.revision
    }

    pub fn instance_id(&self) -> MujocoSpecId {
        self.instance_id
    }

    pub fn asset_source(&self) -> AssetSourceId<'static> {
        self.asset_source.clone()
    }
}

/// Main-thread storage for live [`MjSpec`] instances, indexed by the same
/// [`AssetId<MujocoSpec>`] / [`Handle<MujocoSpec>`] key as
/// `Assets<MujocoSpec>`.
///
/// Read-only systems can take `NonSend<MjSpecStore>` to borrow `&MjSpec`
/// directly using `&Handle<MujocoSpec>` or `AssetId<MujocoSpec>`. Mutating or
/// allocating specs goes through [`MujocoSpecs`] so `Assets<MujocoSpec>`
/// revisions and [`AssetEvent`]s stay in sync.
#[derive(Default)]
pub struct MjSpecStore {
    specs: HashMap<AssetId<MujocoSpec>, MjSpec>,
}

impl MjSpecStore {
    pub fn get(&self, id: impl Into<AssetId<MujocoSpec>>) -> Option<&MjSpec> {
        self.specs.get(&id.into())
    }

    pub fn contains(&self, id: impl Into<AssetId<MujocoSpec>>) -> bool {
        self.specs.contains_key(&id.into())
    }

    pub fn len(&self) -> usize {
        self.specs.len()
    }

    pub fn is_empty(&self) -> bool {
        self.specs.is_empty()
    }
}

/// Main-thread [`SystemParam`] pairing [`Assets<MujocoSpec>`] metadata/handles
/// with the live [`MjSpec`] instances in [`MjSpecStore`].
#[derive(SystemParam)]
pub struct MujocoSpecs<'w> {
    assets: ResMut<'w, Assets<MujocoSpec>>,
    store: NonSendMut<'w, MjSpecStore>,
}

impl MujocoSpecs<'_> {
    /// Registers an existing [`MjSpec`] and returns a standard refcounted
    /// [`Handle<MujocoSpec>`].
    pub fn add(&mut self, spec: MjSpec) -> Handle<MujocoSpec> {
        let handle = self.assets.add(MujocoSpec::empty_proxy());
        self.store.specs.insert(handle.id(), spec);
        handle
    }

    /// Creates a new empty [`MjSpec`] and returns its [`Handle<MujocoSpec>`].
    pub fn add_empty(&mut self) -> Handle<MujocoSpec> {
        self.add(MjSpec::new())
    }

    /// Returns metadata for `id` without marking the asset modified.
    pub fn metadata(&self, id: impl Into<AssetId<MujocoSpec>>) -> Option<&MujocoSpec> {
        self.assets.get(id)
    }

    /// Returns whether a live or pending [`MujocoSpec`] exists for `id`.
    pub fn contains(&self, id: impl Into<AssetId<MujocoSpec>>) -> bool {
        let id = id.into();
        self.store.specs.contains_key(&id) || self.assets.contains(id)
    }

    /// Immutably borrows the live [`MjSpec`] for `id`.
    pub fn get(&self, id: impl Into<AssetId<MujocoSpec>>) -> Option<&MjSpec> {
        self.store.specs.get(&id.into())
    }

    /// Mutably borrows the live [`MjSpec`] for `id`, advancing its revision and
    /// emitting [`AssetEvent::Modified`].
    pub fn get_mut(&mut self, id: impl Into<AssetId<MujocoSpec>>) -> Option<&mut MjSpec> {
        let id = id.into();
        self.ensure_extracted(id);
        let mut proxy = self.assets.get_mut(id)?;
        proxy.bump_revision();
        self.store.specs.get_mut(&id)
    }

    /// Mutably borrows the live [`MjSpec`] for `id` without advancing its
    /// revision or emitting [`AssetEvent::Modified`].
    pub fn get_mut_untracked(&mut self, id: impl Into<AssetId<MujocoSpec>>) -> Option<&mut MjSpec> {
        let id = id.into();
        self.ensure_extracted(id);
        self.store.specs.get_mut(&id)
    }

    /// Clones the [`MjSpec`] for `id` into a new independent asset handle,
    /// reusing VFS leases without copying resource buffers.
    pub fn try_clone(
        &mut self,
        id: impl Into<AssetId<MujocoSpec>>,
    ) -> Result<Option<Handle<MujocoSpec>>, MjEditError> {
        let id = id.into();
        self.ensure_extracted(id);
        let Some(proxy) = self.assets.get(id) else {
            return Ok(None);
        };
        let Some(spec) = self.store.specs.get(&id) else {
            return Ok(None);
        };
        let cloned_spec = spec.try_clone()?;
        let cloned_proxy = proxy.clone_proxy();
        let handle = self.assets.add(cloned_proxy);
        self.store.specs.insert(handle.id(), cloned_spec);
        Ok(Some(handle))
    }

    fn ensure_extracted(&mut self, id: AssetId<MujocoSpec>) {
        if let Some(proxy) = self.assets.get_mut_untracked(id)
            && let Some(spec) = proxy.take_incoming()
        {
            self.store.specs.insert(id, spec);
        }
    }
}

/// Compilation helpers directly on [`MjSpec`] using the shared [`MujocoVfs`].
pub trait MjSpecExt {
    fn compile_with(&mut self, vfs: &MujocoVfs) -> Result<MjModel, MjEditError>;

    fn recompile_with<M: ModelTypeMut>(
        &mut self,
        vfs: &MujocoVfs,
        data: MjData<M>,
    ) -> Result<MjData<M>, MjEditError>;
}

impl MjSpecExt for MjSpec {
    fn compile_with(&mut self, vfs: &MujocoVfs) -> Result<MjModel, MjEditError> {
        vfs.read(|mj_vfs| self.compile_with_vfs(mj_vfs))
    }

    fn recompile_with<M: ModelTypeMut>(
        &mut self,
        vfs: &MujocoVfs,
        mut data: MjData<M>,
    ) -> Result<MjData<M>, MjEditError> {
        let raw_spec = unsafe { self.ffi_mut() };

        let result = vfs.read(|mj_vfs| {
            let raw_vfs = mj_vfs.ffi();
            let raw_model = unsafe { data.model_mut().ffi_mut() as *mut _ };
            let raw_data = unsafe { data.ffi_mut() as *mut _ };
            unsafe { mujoco_c::mj_recompile(raw_spec, raw_vfs, raw_model, raw_data) }
        });

        if result != 0 {
            // data and model are deleted by MuJoCo when mj_recompile fails.
            // Prevent double-free of the invalidated FFI pointers.
            std::mem::forget(data);

            let error = unsafe { mujoco_c::mjs_getError(raw_spec) };
            let error = if error.is_null() {
                "Unknown error".to_owned()
            } else {
                unsafe { std::ffi::CStr::from_ptr(error) }
                    .to_string_lossy()
                    .into_owned()
            };
            Err(MjEditError::CompileFailed(error))
        } else {
            Ok(data)
        }
    }
}

/// Maps an editable [`MujocoItem`] category directly to its `mujoco_rs` mutable
/// spec handle.
pub trait EditableMujocoItem: MujocoItem + 'static {
    type MjType;

    fn find_mut<'a>(spec: &'a mut MjSpec, name: &str) -> Option<&'a mut Self::MjType>;
}

impl EditableMujocoItem for MujocoBody {
    type MjType = MjsBody;

    fn find_mut<'a>(spec: &'a mut MjSpec, name: &str) -> Option<&'a mut Self::MjType> {
        spec.body_mut(name)
    }
}

impl EditableMujocoItem for MujocoGeom {
    type MjType = MjsGeom;

    fn find_mut<'a>(spec: &'a mut MjSpec, name: &str) -> Option<&'a mut Self::MjType> {
        spec.geom_mut(name)
    }
}

impl EditableMujocoItem for MujocoSite {
    type MjType = MjsSite;

    fn find_mut<'a>(spec: &'a mut MjSpec, name: &str) -> Option<&'a mut Self::MjType> {
        spec.site_mut(name)
    }
}

impl EditableMujocoItem for MujocoMeshAsset {
    type MjType = MjsMesh;

    fn find_mut<'a>(spec: &'a mut MjSpec, name: &str) -> Option<&'a mut Self::MjType> {
        spec.mesh_mut(name)
    }
}

impl EditableMujocoItem for MujocoMaterialAsset {
    type MjType = MjsMaterial;

    fn find_mut<'a>(spec: &'a mut MjSpec, name: &str) -> Option<&'a mut Self::MjType> {
        spec.material_mut(name)
    }
}

impl EditableMujocoItem for MujocoTextureAsset {
    type MjType = MjsTexture;

    fn find_mut<'a>(spec: &'a mut MjSpec, name: &str) -> Option<&'a mut Self::MjType> {
        spec.texture_mut(name)
    }
}

fn sync_spec_store(
    mut events: MessageReader<AssetEvent<MujocoSpec>>,
    mut assets: ResMut<Assets<MujocoSpec>>,
    mut store: NonSendMut<MjSpecStore>,
) {
    for event in events.read() {
        match *event {
            AssetEvent::Added { id } | AssetEvent::Modified { id } => {
                if let Some(proxy) = assets.get_mut_untracked(id)
                    && let Some(spec) = proxy.take_incoming()
                {
                    store.specs.insert(id, spec);
                }
            }
            AssetEvent::Removed { id } => {
                if !assets.contains(id) {
                    store.specs.remove(&id);
                }
            }
            AssetEvent::LoadedWithDependencies { .. } | AssetEvent::Unused { .. } => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use std::path::PathBuf;

    use bevy::{
        asset::{
            AssetPlugin, LoadState,
            io::{
                AssetSourceBuilder, AssetSourceId,
                memory::{Dir, MemoryAssetReader},
            },
        },
        ecs::system::RunSystemOnce,
    };

    use super::*;
    use crate::mujoco_simulation::{
        self, MujocoSimulation, MujocoSimulationData, identification::MujocoItemIndex,
    };

    fn test_app() -> App {
        let mut app = App::new();
        app.add_plugins((
            MinimalPlugins,
            AssetPlugin::default(),
            super::super::vfs::plugin,
            plugin,
            super::super::asset_loader::plugin,
        ));
        app
    }

    #[test]
    fn procedural_add_edit_clone_and_drop_cleanup() {
        let mut app = test_app();

        let (original, cloned) = app
            .world_mut()
            .run_system_once(|mut specs: MujocoSpecs| {
                let handle = specs.add_empty();
                {
                    let spec = specs.get_mut(&handle).expect("spec exists");
                    spec.world_body_mut()
                        .add_body()
                        .with_name("trunk")
                        .add_geom()
                        .with_name("box")
                        .with_type(MjtGeomBase::mjGEOM_BOX)
                        .with_size([0.5, 0.5, 0.5]);
                }
                assert_eq!(specs.metadata(&handle).unwrap().revision(), 1);
                assert!(specs.get(&handle).unwrap().body("trunk").is_some());

                let cloned = specs.try_clone(&handle).unwrap().expect("cloned handle");
                assert_ne!(
                    specs.metadata(&handle).unwrap().instance_id(),
                    specs.metadata(&cloned).unwrap().instance_id()
                );
                assert_eq!(specs.metadata(&cloned).unwrap().revision(), 0);

                // Mutating the clone does not affect the original.
                specs
                    .get_mut(&cloned)
                    .unwrap()
                    .world_body_mut()
                    .add_body()
                    .with_name("extra");
                assert!(specs.get(&cloned).unwrap().body("extra").is_some());
                assert!(specs.get(&handle).unwrap().body("extra").is_none());

                (handle, cloned)
            })
            .unwrap();

        let original_id = original.id();
        let cloned_id = cloned.id();
        assert_eq!(app.world().non_send::<MjSpecStore>().len(), 2);

        drop(cloned);
        app.update();
        assert!(!app.world().non_send::<MjSpecStore>().contains(cloned_id));
        assert!(app.world().non_send::<MjSpecStore>().contains(original_id));

        drop(original);
        app.update();
        assert!(app.world().non_send::<MjSpecStore>().is_empty());
    }

    #[test]
    fn loaded_xml_uses_shared_vfs_extracts_to_store_and_cleans_up() {
        let dir = Dir::default();
        dir.insert_asset(
            std::path::Path::new("robot.xml"),
            br#"<mujoco>
                <asset>
                    <mesh name="tet" file="meshes/tet.obj"/>
                </asset>
                <worldbody>
                    <body name="base">
                        <geom name="mesh_geom" type="mesh" mesh="tet"/>
                    </body>
                </worldbody>
            </mujoco>"#,
        );
        dir.insert_asset(
            std::path::Path::new("meshes/tet.obj"),
            b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nf 1 2 3\nf 1 2 4\nf 1 3 4\nf 2 3 4\n",
        );

        let reader = MemoryAssetReader { root: dir };
        let mut app = App::new();
        app.register_asset_source(
            AssetSourceId::from("mem"),
            AssetSourceBuilder::new(move || Box::new(reader.clone())),
        );
        app.add_plugins((
            MinimalPlugins,
            AssetPlugin::default(),
            mujoco_simulation::vfs::plugin,
            plugin,
            mujoco_simulation::asset_loader::plugin,
            mujoco_simulation::identification::plugin,
            mujoco_simulation::components::plugin,
            mujoco_simulation::simulation_sync::plugin,
        ));

        let handle: Handle<MujocoSpec> = app
            .world()
            .resource::<AssetServer>()
            .load("mem://robot.xml");
        let sim = app
            .world_mut()
            .spawn(MujocoSimulation(handle.clone()))
            .id();

        #[derive(Resource, Default)]
        struct RecompileCount(usize);

        app.init_resource::<RecompileCount>().add_observer(
            |_e: On<mujoco_simulation::simulation_sync::MujocoSpecRecompiled>,
             mut count: ResMut<RecompileCount>| {
                count.0 += 1;
            },
        );

        for _ in 0..200 {
            app.update();
            if matches!(
                app.world()
                    .resource::<AssetServer>()
                    .get_load_state(&handle),
                Some(LoadState::Loaded)
            ) && app.world().get::<MujocoSimulationData>(sim).is_some()
            {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(2));
        }

        let mesh_path = PathBuf::from("meshes/tet.obj");
        assert!(app.world().get::<MujocoSimulationData>(sim).is_some());
        assert!(app.world().non_send::<MjSpecStore>().contains(&handle));
        assert_eq!(app.world().resource::<MujocoVfs>().ref_count(&mesh_path), 1);
        assert!(
            app.world()
                .get::<MujocoItemIndex>(sim)
                .unwrap()
                .get_by_name::<MujocoBody>("base")
                .is_some()
        );
        assert_eq!(app.world().resource::<RecompileCount>().0, 1);

        // Subsequent frames must not trigger spurious recompiles.
        app.update();
        app.update();
        assert_eq!(app.world().resource::<RecompileCount>().0, 1);

        // Cloning reuses VFS leases without copying buffers.
        let cloned = app
            .world_mut()
            .run_system_once(move |mut specs: MujocoSpecs| {
                specs.try_clone(&handle).unwrap().unwrap()
            })
            .unwrap();
        assert_eq!(app.world().resource::<MujocoVfs>().ref_count(&mesh_path), 2);

        // Dropping the simulation and cloned handle drops all specs and VFS entries.
        app.world_mut().entity_mut(sim).despawn();
        drop(cloned);
        app.update();
        app.update();
        assert!(app.world().non_send::<MjSpecStore>().is_empty());
        assert_eq!(app.world().resource::<MujocoVfs>().ref_count(&mesh_path), 0);
        assert!(!app.world().resource::<MujocoVfs>().contains_buffer(&mesh_path));
    }

    #[test]
    fn hot_reload_replaces_spec_in_store_and_recompiles() {
        let mut app = App::new();
        app.add_plugins((
            MinimalPlugins,
            AssetPlugin::default(),
            mujoco_simulation::vfs::plugin,
            plugin,
            mujoco_simulation::asset_loader::plugin,
            mujoco_simulation::identification::plugin,
            mujoco_simulation::components::plugin,
            mujoco_simulation::simulation_sync::plugin,
        ));

        let v1_spec = MjSpec::from_xml_string(
            r#"<mujoco><worldbody><body name="v1_body"/></worldbody></mujoco>"#,
        )
        .unwrap();
        // SAFETY: Freshly parsed spec; never cloned and nothing attached.
        let v1_proxy = MujocoSpec::from_sendable(
            unsafe { v1_spec.into_sendable() },
            Vec::new(),
            AssetSourceId::Default,
        );
        let handle = app
            .world_mut()
            .resource_mut::<Assets<MujocoSpec>>()
            .add(v1_proxy);
        let sim = app
            .world_mut()
            .spawn(MujocoSimulation(handle.clone()))
            .id();
        app.update();

        assert!(
            app.world()
                .get::<MujocoItemIndex>(sim)
                .unwrap()
                .get_by_name::<MujocoBody>("v1_body")
                .is_some()
        );

        let v2_spec = MjSpec::from_xml_string(
            r#"<mujoco><worldbody><body name="v2_body"/></worldbody></mujoco>"#,
        )
        .unwrap();
        // SAFETY: Freshly parsed spec; never cloned and nothing attached.
        let v2_proxy = MujocoSpec::from_sendable(
            unsafe { v2_spec.into_sendable() },
            Vec::new(),
            AssetSourceId::Default,
        );
        app.world_mut()
            .resource_mut::<Assets<MujocoSpec>>()
            .insert(handle.id(), v2_proxy)
            .unwrap();
        app.update();

        let index = app.world().get::<MujocoItemIndex>(sim).unwrap();
        assert!(index.get_by_name::<MujocoBody>("v1_body").is_none());
        assert!(index.get_by_name::<MujocoBody>("v2_body").is_some());
        assert!(
            app.world()
                .non_send::<MjSpecStore>()
                .get(&handle)
                .unwrap()
                .body("v2_body")
                .is_some()
        );
    }

    #[test]
    fn editable_mujoco_item_finds_all_supported_categories() {
        let mut spec = MjSpec::from_xml_string(
            r#"<mujoco>
                <asset>
                    <mesh name="m" vertex="0 0 0 1 0 0 0 1 0 0 0 1"/>
                    <texture name="t" type="2d" builtin="flat" width="2" height="2"/>
                    <material name="mat" texture="t"/>
                </asset>
                <worldbody>
                    <body name="b">
                        <geom name="g" type="box" size="1 1 1" material="mat"/>
                        <site name="s" size="0.1"/>
                    </body>
                </worldbody>
            </mujoco>"#,
        )
        .unwrap();

        assert!(MujocoBody::find_mut(&mut spec, "b").is_some());
        assert!(MujocoGeom::find_mut(&mut spec, "g").is_some());
        assert!(MujocoSite::find_mut(&mut spec, "s").is_some());
        assert!(MujocoMeshAsset::find_mut(&mut spec, "m").is_some());
        assert!(MujocoMaterialAsset::find_mut(&mut spec, "mat").is_some());
        assert!(MujocoTextureAsset::find_mut(&mut spec, "t").is_some());
        assert!(MujocoGeom::find_mut(&mut spec, "missing").is_none());
    }
}
