use bevy::prelude::*;

pub mod body;
pub mod geom;
pub mod site;
mod visual_items;

pub(super) fn plugin(app: &mut App) {
    app.add_plugins((
        body::MujocoBody::plugin,
        geom::MujocoGeom::plugin,
        site::MujocoSite::plugin,
    ));
}
