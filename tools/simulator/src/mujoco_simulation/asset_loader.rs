use std::path::PathBuf;

use bevy::{
    asset::{AssetLoader, AssetPath, AsyncReadExt, LoadContext, io::Reader},
    platform::collections::HashSet,
    prelude::*,
};
use mujoco_rs::{
    prelude::*,
    wrappers::{
        MjVfs,
        mj_editing::{MjsHfield, MjsMesh, MjsSkin, MjsTexture, MjtBuiltin, MjtEmbed},
    },
};

use super::{spec::MujocoSpec, vfs::MujocoVfs};

pub(super) fn plugin(app: &mut App) {
    app.init_asset_loader::<MjcfLoader>();
}

#[derive(TypePath)]
pub struct MjcfLoader {
    vfs: MujocoVfs,
}

impl FromWorld for MjcfLoader {
    fn from_world(world: &mut World) -> Self {
        world.init_resource::<MujocoVfs>();
        Self {
            vfs: world.resource::<MujocoVfs>().clone(),
        }
    }
}

impl AssetLoader for MjcfLoader {
    type Asset = MujocoSpec;

    type Settings = ();

    type Error = BevyError;

    fn extensions(&self) -> &[&str] {
        &["xml"]
    }

    async fn load(
        &self,
        reader: &mut dyn Reader,
        _settings: &Self::Settings,
        load_context: &mut LoadContext<'_>,
    ) -> Result<Self::Asset, Self::Error> {
        let mut spec_src = String::new();
        reader.read_to_string(&mut spec_src).await?;

        let asset_source = load_context.path().source().clone_owned();

        let (deps, spec) = {
            let mut parse_vfs = MjVfs::new();
            parse_vfs.add_from_buffer(load_context.path().path(), spec_src.as_bytes())?;

            // <model> references fail here because parse_vfs only contains this XML.
            let spec = MjSpec::from_xml_vfs(load_context.path().path(), &parse_vfs)?;

            let meshdir = spec.compiler().meshdir();
            let texturedir = spec.compiler().texturedir();
            let mut seen = HashSet::new();
            let deps: Vec<AssetPath<'static>> = spec
                .mesh_iter()
                .map(MjsMesh::file)
                .chain(spec.hfield_iter().map(MjsHfield::file))
                .chain(spec.skin_iter().map(MjsSkin::file))
                .map(|file| (meshdir, file))
                .chain(
                    spec.texture_iter()
                        .filter(|texture| texture.builtin() == MjtBuiltin::mjBUILTIN_NONE)
                        .map(MjsTexture::file)
                        .map(|file| (texturedir, file)),
                )
                .filter(|(_, file)| !file.is_empty())
                .map(|(directory, file)| {
                    AssetPath::from(resolve_resource_path(&spec, directory, file))
                        .with_source(asset_source.clone())
                })
                .filter(|path| seen.insert(path.clone()))
                .collect();

            (deps, spec)
        };

        // SAFETY: Freshly parsed spec; never cloned and nothing attached.
        let spec = unsafe { spec.into_sendable() };

        // Load all dependency bytes outside the shared VFS lock.
        let mut loaded_deps = Vec::with_capacity(deps.len());
        for dep in deps {
            info!("Loading dependency: {dep}");
            let dep_bytes = load_context.read_asset_bytes(dep.clone()).await?;
            loaded_deps.push((dep.path().to_path_buf(), dep_bytes));
        }

        let mut vfs_leases = Vec::with_capacity(loaded_deps.len());
        for (path, bytes) in loaded_deps {
            // Use the exact compiler lookup path, preserving directories and case.
            let lease = self.vfs.insert_buffer(path.clone(), &bytes).map_err(|err| {
                format!(
                    "Failed to add dependency {} to VFS: {err:?}",
                    path.display()
                )
            })?;
            vfs_leases.push(lease);
        }

        let mut spec = spec.take();
        // MuJoCo rejects embed=false for files served from an in-memory VFS.
        // Bevy owns resource I/O, so retain the decoded pixels in the model.
        for texture in spec.texture_iter_mut() {
            if texture.builtin() == MjtBuiltin::mjBUILTIN_NONE
                && !texture.file().is_empty()
                && texture.embed() == MjtEmbed::mjEMBED_FALSE
            {
                warn!(
                    file = texture.file(),
                    "Embedding by-reference texture for Bevy's in-memory VFS"
                );
                texture.set_embed(MjtEmbed::mjEMBED_TRUE);
            }
        }

        // SAFETY: Freshly parsed spec; never cloned and nothing attached.
        let sendable = unsafe { spec.into_sendable() };
        Ok(MujocoSpec::from_sendable(
            sendable,
            vfs_leases,
            asset_source,
        ))
    }
}

/// MuJoCo combines compiler directories with filenames, then the model directory.
/// An absolute path overrides preceding directories; both slash styles are separators.
/// The parser has already applied `assetdir` defaults to the compiler directories.
///
/// (AI Slop)
pub(super) fn resolve_resource_path(spec: &MjSpec, directory: &str, file: &str) -> PathBuf {
    fn join(base: &str, path: &str) -> String {
        let path = path.replace('\\', "/");
        if base.is_empty() || path.starts_with('/') || path.contains(":/") {
            path
        } else {
            let base = base.replace('\\', "/");
            let separator = if base.ends_with('/') { "" } else { "/" };
            format!("{base}{separator}{path}")
        }
    }

    let file = if spec.strippath() {
        file.rsplit(['/', '\\']).next().unwrap_or(file)
    } else {
        file
    };
    let full_path = join(spec.modelfiledir(), &join(directory, file));
    // Match MuJoCo FilePath::PathReduce, including repeated separators, so VFS
    // lookups match exactly rather than falling back to an ambiguous basename.
    let prefix_len = if full_path.starts_with('/') {
        1
    } else {
        full_path.find(":/").map_or(0, |index| index + 2)
    };
    let (prefix, rest) = full_path.split_at(prefix_len);
    let mut components = Vec::new();
    let mut segments = rest.split('/');
    let filename = segments.next_back().unwrap_or("");
    for component in segments {
        match component {
            "." => {}
            ".." if components.last().is_some_and(|last| *last != "..") => {
                components.pop();
            }
            _ => components.push(component),
        }
    }
    components.push(filename);
    PathBuf::from(format!("{prefix}{}", components.join("/")))
}
