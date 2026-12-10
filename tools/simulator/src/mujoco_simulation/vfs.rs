use std::{
    path::{Path, PathBuf},
    sync::{Arc, PoisonError, RwLock},
};

use bevy::{platform::collections::HashMap, prelude::*};
use mujoco_rs::{error::MjVfsError, wrappers::MjVfs};

pub(super) fn plugin(app: &mut App) {
    app.init_resource::<MujocoVfs>();
}

/// Shared MuJoCo virtual file system backed by Bevy-loaded asset buffers.
///
/// Entries are reference-counted via [`VfsLease`] and removed from the
/// underlying [`MjVfs`] once all leases drop. Each Bevy [`App`] owns its own
/// instance through this resource.
#[derive(Resource, Clone, Default)]
pub struct MujocoVfs(Arc<RwLock<SharedVfs>>);

#[derive(Default)]
struct SharedVfs {
    vfs: MjVfs,
    refs: HashMap<PathBuf, usize>,
}

/// Keeps a registered buffer alive inside [`MujocoVfs`].
///
/// Cloning increments the reference count without copying the buffer; dropping
/// decrements it and deletes the file from MuJoCo's VFS when the last lease ends.
pub struct VfsLease {
    vfs: MujocoVfs,
    path: PathBuf,
}

impl Clone for VfsLease {
    fn clone(&self) -> Self {
        let mut shared = self.vfs.0.write().unwrap_or_else(PoisonError::into_inner);
        if let Some(count) = shared.refs.get_mut(&self.path) {
            *count += 1;
        }
        Self {
            vfs: self.vfs.clone(),
            path: self.path.clone(),
        }
    }
}

impl Drop for VfsLease {
    fn drop(&mut self) {
        let mut shared = self.vfs.0.write().unwrap_or_else(PoisonError::into_inner);
        let Some(count) = shared.refs.get_mut(&self.path) else {
            return;
        };
        *count = count.saturating_sub(1);
        if *count == 0 {
            shared.refs.remove(&self.path);
            let _ = shared.vfs.delete_file(&self.path);
        }
    }
}

impl MujocoVfs {
    /// Registers `buffer` under `path` and returns a [`VfsLease`].
    ///
    /// If `path` already exists, its contents are replaced in place (so asset
    /// hot-reloads pick up fresh bytes) and its reference count is incremented.
    pub fn insert_buffer(
        &self,
        path: impl Into<PathBuf>,
        buffer: &[u8],
    ) -> Result<VfsLease, MjVfsError> {
        let path = path.into();
        if path.to_str().is_none() {
            return Err(MjVfsError::InvalidUtf8Path);
        }
        if i32::try_from(buffer.len()).is_err() {
            return Err(MjVfsError::BufferTooLarge);
        }

        let shared = &mut *self.0.write().unwrap_or_else(PoisonError::into_inner);

        if let Some(count) = shared.refs.get_mut(&path) {
            let _ = shared.vfs.delete_file(&path);
            if let Err(err) = shared.vfs.add_from_buffer(&path, buffer) {
                shared.refs.remove(&path);
                return Err(err);
            }
            *count += 1;
        } else {
            shared.vfs.add_from_buffer(&path, buffer)?;
            shared.refs.insert(path.clone(), 1);
        }

        Ok(VfsLease {
            vfs: self.clone(),
            path,
        })
    }

    /// Runs `f` with a shared reference to the underlying [`MjVfs`].
    pub fn read<R>(&self, f: impl FnOnce(&MjVfs) -> R) -> R {
        let shared = self.0.read().unwrap_or_else(PoisonError::into_inner);
        f(&shared.vfs)
    }

    /// Returns the number of live [`VfsLease`]s referencing `path`.
    pub fn ref_count(&self, path: impl AsRef<Path>) -> usize {
        let shared = self.0.read().unwrap_or_else(PoisonError::into_inner);
        shared.refs.get(path.as_ref()).copied().unwrap_or(0)
    }

    #[cfg(test)]
    pub(crate) fn contains_buffer(&self, path: impl AsRef<Path>) -> bool {
        let mut shared = self.0.write().unwrap_or_else(PoisonError::into_inner);
        shared.vfs.contains_buffer(path)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mujoco_rs::prelude::*;

    #[test]
    fn lease_clone_and_drop_manage_vfs_refcounts() {
        let vfs = MujocoVfs::default();
        let path = PathBuf::from("meshes/tri.obj");
        let obj = b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nf 1 2 3\nf 1 2 4\nf 1 3 4\nf 2 3 4\n";

        let lease_a = vfs.insert_buffer(path.clone(), obj).unwrap();
        assert_eq!(vfs.ref_count(&path), 1);
        assert!(vfs.contains_buffer(&path));

        let lease_b = lease_a.clone();
        assert_eq!(vfs.ref_count(&path), 2);

        drop(lease_a);
        assert_eq!(vfs.ref_count(&path), 1);
        assert!(vfs.contains_buffer(&path));

        drop(lease_b);
        assert_eq!(vfs.ref_count(&path), 0);
        assert!(!vfs.contains_buffer(&path));
    }

    #[test]
    fn reinsert_replaces_buffer_and_survives_old_lease_drop() {
        let vfs = MujocoVfs::default();
        let path = PathBuf::from("meshes/box.obj");
        let v1 = b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nf 1 2 3\nf 1 2 4\nf 1 3 4\nf 2 3 4\n";
        let v2 = b"v 0 0 0\nv 2 0 0\nv 0 2 0\nv 0 0 2\nf 1 2 3\nf 1 2 4\nf 1 3 4\nf 2 3 4\n";

        let old_lease = vfs.insert_buffer(path.clone(), v1).unwrap();
        let new_lease = vfs.insert_buffer(path.clone(), v2).unwrap();
        assert_eq!(vfs.ref_count(&path), 2);

        drop(old_lease);
        assert_eq!(vfs.ref_count(&path), 1);
        assert!(vfs.contains_buffer(&path));

        let mut spec = MjSpec::from_xml_string(
            r#"<mujoco><asset><mesh name="m" file="meshes/box.obj"/></asset></mujoco>"#,
        )
        .unwrap();
        let model = vfs.read(|mj_vfs| spec.compile_with_vfs(mj_vfs)).unwrap();
        // MuJoCo rotates compiled vertices into principal-inertia axes, so check
        // the rotation-invariant maximum pairwise vertex distance (2*sqrt(2) vs sqrt(2)).
        let verts = model.mesh_vert();
        let max_edge_len = verts
            .iter()
            .flat_map(|a| {
                verts.iter().map(move |b| {
                    let dx = a[0] - b[0];
                    let dy = a[1] - b[1];
                    let dz = a[2] - b[2];
                    (dx * dx + dy * dy + dz * dz).sqrt()
                })
            })
            .fold(0.0_f32, f32::max);
        assert!(
            (max_edge_len - 2.0 * std::f32::consts::SQRT_2).abs() < 1e-4,
            "expected v2 edge length {}, got {max_edge_len}",
            2.0 * std::f32::consts::SQRT_2
        );

        drop(new_lease);
        assert_eq!(vfs.ref_count(&path), 0);
        assert!(!vfs.contains_buffer(&path));
    }
}
