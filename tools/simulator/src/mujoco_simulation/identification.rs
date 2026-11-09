use bevy::{
    ecs::{component::ComponentIdFor, lifecycle::HookContext, world::DeferredWorld},
    platform::collections::{Equivalent, HashMap},
    prelude::*,
};

pub(super) fn plugin(app: &mut App) {
    app.register_type::<MujocoItems>()
        .register_type::<MujocoItemOf>()
        .register_type::<MujocoItemIndex>()
        .register_type::<MujocoItemName>()
        .register_type::<MujocoItemId>()
        .add_observer(MujocoItemOf::on_inserted)
        .add_observer(MujocoItemOf::on_discarded);
}

/// All entities that are part of a single Mujoco simulation instance.
#[derive(Component, Reflect)]
#[reflect(Component)]
#[relationship_target(relationship = MujocoItemOf, linked_spawn)]
pub struct MujocoItems(Vec<Entity>);

/// The simulation that owns an item's identities.
#[derive(Component, Reflect, Deref, Clone, PartialEq, Eq, Debug)]
#[reflect(Component)]
#[relationship(relationship_target = MujocoItems)]
pub struct MujocoItemOf(pub Entity);

/// A named item's identity within its simulation and item type, across
/// compilations. Unnamed items have no name component.
#[derive(Component, Reflect, Debug, Clone, PartialEq, Eq, Hash)]
#[require(MujocoItemOf = Required)]
#[reflect(Component)]
#[component(immutable, on_insert = MujocoItemName::on_inserted, on_discard = MujocoItemName::on_discarded)]
pub struct MujocoItemName(pub super::MujocoItemType, pub String);

/// The item's index in the current compiled model, refreshed on every
/// compilation. IDs are reused after re-compilation. ID-only entities may
/// represent different items after re-compilation. User components on them are
/// unsupported; use named items when identity continuity is needed.
#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[require(MujocoItemOf = Required)]
#[component(immutable, on_insert = MujocoItemId::on_inserted, on_discard = MujocoItemId::on_discarded)]
#[reflect(Component)]
pub struct MujocoItemId(pub super::MujocoItemType, pub usize);

impl MujocoItemName {
    pub fn new<Scope: super::MujocoItem + 'static>(name: impl Into<String>) -> Self {
        Self(Scope::ITEM_TYPE, name.into())
    }

    pub fn scope(&self) -> super::MujocoItemType {
        self.0
    }

    pub fn name(&self) -> &str {
        &self.1
    }
}

impl MujocoItemId {
    pub fn new<Scope: super::MujocoItem + 'static>(id: usize) -> Self {
        Self(Scope::ITEM_TYPE, id)
    }

    pub fn scope(&self) -> super::MujocoItemType {
        self.0
    }

    pub fn id(&self) -> usize {
        self.1
    }
}

impl Equivalent<MujocoItemName> for (super::MujocoItemType, &str) {
    fn equivalent(&self, other: &MujocoItemName) -> bool {
        self.0 == other.0 && self.1 == other.1
    }
}

impl Equivalent<MujocoItemId> for (super::MujocoItemType, usize) {
    fn equivalent(&self, other: &MujocoItemId) -> bool {
        self.0 == other.0 && self.1 == other.1
    }
}

#[derive(Component, Reflect, Debug, Default)]
pub struct MujocoItemIndex {
    by_name: HashMap<MujocoItemName, Entity>,
    by_id: HashMap<MujocoItemId, Entity>,
}

impl MujocoItemIndex {
    pub fn get_by_name<Scope: super::MujocoItem + 'static>(&self, name: &str) -> Option<Entity> {
        self.by_name.get(&(Scope::ITEM_TYPE, name)).copied()
    }

    pub fn get_by_id<Scope: super::MujocoItem + 'static>(&self, id: usize) -> Option<Entity> {
        self.by_id.get(&(Scope::ITEM_TYPE, id)).copied()
    }
}

impl MujocoItemOf {
    fn on_inserted(
        e: On<Insert<Self>>,
        items: Query<(
            &MujocoItemOf,
            Option<&MujocoItemName>,
            Option<&MujocoItemId>,
        )>,
        mut indexes: Query<&mut MujocoItemIndex>,
        owner_component: ComponentIdFor<Self>,
        name_component: ComponentIdFor<MujocoItemName>,
        id_component: ComponentIdFor<MujocoItemId>,
    ) {
        let trigger = e.trigger();

        // Initial ownership insertion is covered by the identity insertion hooks.
        if !trigger
            .old_archetype
            .is_some_and(|archetype| archetype.contains(*owner_component))
        {
            return;
        }

        let (owner, name, id) = items.get(e.entity).unwrap();

        // Identities inserted/replaced in this operation have already indexed themselves.
        let name = name.filter(|_| !trigger.components.contains(&*name_component));
        let id = id.filter(|_| !trigger.components.contains(&*id_component));
        if name.is_none() && id.is_none() {
            return;
        }

        let mut index = indexes
            .get_mut(owner.0)
            .expect("MujocoItemOf entity should have MujocoItemIndex");

        if let Some(name) = name {
            index.by_name.insert(name.clone(), e.entity);
        }
        if let Some(id) = id {
            index.by_id.insert(*id, e.entity);
        }
    }

    fn on_discarded(
        e: On<Discard<Self>>,
        items: Query<(
            &MujocoItemOf,
            Option<&MujocoItemName>,
            Option<&MujocoItemId>,
        )>,
        mut indexes: Query<&mut MujocoItemIndex>,
        owner_component: ComponentIdFor<Self>,
        name_component: ComponentIdFor<MujocoItemName>,
        id_component: ComponentIdFor<MujocoItemId>,
    ) {
        let trigger = e.trigger();

        // On removal/despawn the identity discard hooks perform cleanup.
        if !trigger
            .new_archetype
            .is_some_and(|archetype| archetype.contains(*owner_component))
        {
            return;
        }

        let (owner, name, id) = items.get(e.entity).unwrap();

        // Identity discard hooks will clean up identities replaced in this operation.
        let name = name.filter(|_| !trigger.components.contains(&*name_component));
        let id = id.filter(|_| !trigger.components.contains(&*id_component));
        if name.is_none() && id.is_none() {
            return;
        }

        // The owner/index may already be gone when linked items are despawned.
        let Ok(mut index) = indexes.get_mut(owner.0) else {
            return;
        };

        if let Some(name) = name
            && index.by_name.get(name) == Some(&e.entity)
        {
            index.by_name.remove(name);
        }
        if let Some(id) = id
            && index.by_id.get(id) == Some(&e.entity)
        {
            index.by_id.remove(id);
        }
    }
}

impl MujocoItemName {
    fn on_inserted(mut world: DeferredWorld, HookContext { entity, .. }: HookContext) {
        let (name, item) = {
            let (name, item) = world
                .entity(entity)
                .get_components::<(&Self, &MujocoItemOf)>()
                .expect("Invariant violated: MujocoItemName entity should have MujocoItemOf");

            (name.clone(), item.0)
        };

        let mut e = world.entity_mut(item);
        let mut index = e
            .get_components_mut::<&mut MujocoItemIndex>()
            .expect("MujocoItemOf entity should have MujocoItemIndex");

        index.by_name.insert(name, entity);
    }

    fn on_discarded(mut world: DeferredWorld, HookContext { entity, .. }: HookContext) {
        let (name, item) = {
            let (name, item) = world
                .entity(entity)
                .get_components::<(&Self, &MujocoItemOf)>()
                .expect("Invariant violated: MujocoItemName entity should have MujocoItemOf");

            (name.clone(), item.0)
        };

        // Linked despawn can remove the target index before this item's hooks run.
        // Another retained item may already own this numeric slot after reordering.
        if let Some(mut index) = world.get_mut::<MujocoItemIndex>(item)
            && index.by_name.get(&name) == Some(&entity)
        {
            index.by_name.remove(&name);
        }
    }
}

impl MujocoItemId {
    fn on_inserted(mut world: DeferredWorld, HookContext { entity, .. }: HookContext) {
        let (id, item) = {
            let (id, item) = world
                .entity(entity)
                .get_components::<(&Self, &MujocoItemOf)>()
                .expect("Invariant violated: MujocoItemId entity should have MujocoItemOf");

            (*id, item.0)
        };

        let mut e = world.entity_mut(item);
        let mut index = e
            .get_components_mut::<&mut MujocoItemIndex>()
            .expect("MujocoItemOf entity should have MujocoItemIndex");

        index.by_id.insert(id, entity);
    }

    fn on_discarded(mut world: DeferredWorld, HookContext { entity, .. }: HookContext) {
        let (id, item) = {
            let (id, item) = world
                .entity(entity)
                .get_components::<(&Self, &MujocoItemOf)>()
                .expect("Invariant violated: MujocoItemId entity should have MujocoItemOf");

            (*id, item.0)
        };

        // Linked despawn can remove the target index before this item's hooks run.
        // Another retained item may already own this numeric slot after reordering.
        if let Some(mut index) = world.get_mut::<MujocoItemIndex>(item)
            && index.by_id.get(&id) == Some(&entity)
        {
            index.by_id.remove(&id);
        }
    }
}

/// Panics if the required component is missing.
pub struct Required;

impl Required {
    pub fn into<T: Component>(self) -> T {
        panic!("{} component is required", std::any::type_name::<T>())
    }
}
