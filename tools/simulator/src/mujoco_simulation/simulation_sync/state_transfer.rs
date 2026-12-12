use mujoco_rs::{prelude::*, wrappers::traits::ModelType};

/// Transfers simulation state from `old` into `new` by matching elements across
/// models by compiled MuJoCo name.
///
/// Elements that are unnamed, newly introduced, or whose joint type changed
/// retain their default initialization from `MjData::new`.
pub(super) fn transfer_state<M: ModelType>(old: &MjData<M>, new: &mut MjData<M>) {
    transfer_globals(old, new);
    transfer_joints(old, new);
    transfer_actuators(old, new);
    transfer_bodies(old, new);
    transfer_equalities(old, new);
}

fn transfer_globals<M: ModelType>(old: &MjData<M>, new: &mut MjData<M>) {
    new.set_time(old.time());

    let shared = old.userdata().len().min(new.userdata().len());
    if shared > 0 {
        new.userdata_mut()[..shared].copy_from_slice(&old.userdata()[..shared]);
    }
}

fn transfer_joints<M: ModelType>(old: &MjData<M>, new: &mut MjData<M>) {
    let old_model = old.model();
    let new_njnt = new.model().njnt() as usize;

    for new_id in 0..new_njnt {
        let Some(name) = new
            .model()
            .id_to_name(MjtObjBase::mjOBJ_JOINT, new_id)
            .filter(|n| !n.is_empty())
        else {
            continue;
        };
        let Some(old_id) = old_model.name_to_id(MjtObjBase::mjOBJ_JOINT, name) else {
            continue;
        };

        let joint_type = new.model().jnt_type()[new_id];
        if old_model.jnt_type()[old_id] != joint_type {
            continue;
        }

        let (nq, nv) = joint_dims(joint_type);

        let old_qpos = old_model.jnt_qposadr()[old_id] as usize;
        let new_qpos = new.model().jnt_qposadr()[new_id] as usize;
        new.qpos_mut()[new_qpos..new_qpos + nq]
            .copy_from_slice(&old.qpos()[old_qpos..old_qpos + nq]);

        let old_dof = old_model.jnt_dofadr()[old_id] as usize;
        let new_dof = new.model().jnt_dofadr()[new_id] as usize;
        new.qvel_mut()[new_dof..new_dof + nv].copy_from_slice(&old.qvel()[old_dof..old_dof + nv]);
        new.qfrc_applied_mut()[new_dof..new_dof + nv]
            .copy_from_slice(&old.qfrc_applied()[old_dof..old_dof + nv]);
        new.qacc_warmstart_mut()[new_dof..new_dof + nv]
            .copy_from_slice(&old.qacc_warmstart()[old_dof..old_dof + nv]);
    }
}

fn joint_dims(joint_type: MjtJoint) -> (usize, usize) {
    match joint_type {
        MjtJoint::mjJNT_FREE => (7, 6),
        MjtJoint::mjJNT_BALL => (4, 3),
        MjtJoint::mjJNT_SLIDE | MjtJoint::mjJNT_HINGE => (1, 1),
    }
}

fn transfer_actuators<M: ModelType>(old: &MjData<M>, new: &mut MjData<M>) {
    let old_model = old.model();
    let new_nact = new.model().nactuator() as usize;

    for new_id in 0..new_nact {
        let Some(name) = new
            .model()
            .id_to_name(MjtObjBase::mjOBJ_ACTUATOR, new_id)
            .filter(|n| !n.is_empty())
        else {
            continue;
        };
        let Some(old_id) = old_model.name_to_id(MjtObjBase::mjOBJ_ACTUATOR, name) else {
            continue;
        };

        let old_act_adr = old_model.actuator_actadr()[old_id];
        let new_act_adr = new.model().actuator_actadr()[new_id];
        if old_act_adr >= 0 && new_act_adr >= 0 {
            let old_act_num = old_model.actuator_actnum()[old_id].max(0) as usize;
            let new_act_num = new.model().actuator_actnum()[new_id].max(0) as usize;
            let n = old_act_num.min(new_act_num);
            if n > 0 {
                let src = old_act_adr as usize;
                let dst = new_act_adr as usize;
                new.act_mut()[dst..dst + n].copy_from_slice(&old.act()[src..src + n]);
            }
        }

        let old_ctrl_adr = old_model.actuator_ctrladr()[old_id];
        let new_ctrl_adr = new.model().actuator_ctrladr()[new_id];
        if old_ctrl_adr >= 0 && new_ctrl_adr >= 0 {
            let old_ctrl_num = old_model.actuator_ctrlnum()[old_id].max(0) as usize;
            let new_ctrl_num = new.model().actuator_ctrlnum()[new_id].max(0) as usize;
            let n = old_ctrl_num.min(new_ctrl_num);
            if n > 0 {
                let src = old_ctrl_adr as usize;
                let dst = new_ctrl_adr as usize;
                new.ctrl_mut()[dst..dst + n].copy_from_slice(&old.ctrl()[src..src + n]);
            }
        }
    }
}

fn transfer_bodies<M: ModelType>(old: &MjData<M>, new: &mut MjData<M>) {
    let old_model = old.model();
    let new_nbody = new.model().nbody() as usize;

    for new_id in 0..new_nbody {
        let Some(name) = new
            .model()
            .id_to_name(MjtObjBase::mjOBJ_BODY, new_id)
            .filter(|n| !n.is_empty())
        else {
            continue;
        };
        let Some(old_id) = old_model.name_to_id(MjtObjBase::mjOBJ_BODY, name) else {
            continue;
        };

        new.xfrc_applied_mut()[new_id] = old.xfrc_applied()[old_id];

        let old_mocap = old_model.body_mocapid()[old_id];
        let new_mocap = new.model().body_mocapid()[new_id];
        if old_mocap >= 0 && new_mocap >= 0 {
            let src = old_mocap as usize;
            let dst = new_mocap as usize;
            new.mocap_pos_mut()[dst] = old.mocap_pos()[src];
            new.mocap_quat_mut()[dst] = old.mocap_quat()[src];
        }
    }
}

fn transfer_equalities<M: ModelType>(old: &MjData<M>, new: &mut MjData<M>) {
    let old_model = old.model();
    let new_neq = new.model().neq() as usize;

    for new_id in 0..new_neq {
        let Some(name) = new
            .model()
            .id_to_name(MjtObjBase::mjOBJ_EQUALITY, new_id)
            .filter(|n| !n.is_empty())
        else {
            continue;
        };
        let Some(old_id) = old_model.name_to_id(MjtObjBase::mjOBJ_EQUALITY, name) else {
            continue;
        };

        new.eq_active_mut()[new_id] = old.eq_active()[old_id];
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn compile_data(xml: &str) -> MjData<Box<MjModel>> {
        MjData::new(Box::new(MjModel::from_xml_string(xml).unwrap()))
    }

    #[test]
    fn transfers_joints_across_reordered_and_added_models() {
        let mut old = compile_data(
            r#"
            <mujoco>
              <size nuserdata="3"/>
              <worldbody>
                <body name="free_b" pos="0 0 1">
                  <joint name="free_j" type="free"/>
                  <geom type="sphere" size="0.1"/>
                </body>
                <body name="hinge_b" pos="1 0 0">
                  <joint name="hinge_j" type="hinge" axis="0 0 1"/>
                  <geom type="box" size="0.1 0.1 0.1"/>
                </body>
                <body name="ball_b" pos="2 0 0">
                  <joint name="ball_j" type="ball"/>
                  <geom type="sphere" size="0.1"/>
                </body>
                <body name="slide_b" pos="3 0 0">
                  <joint name="slide_j" type="slide" axis="1 0 0"/>
                  <geom type="sphere" size="0.1"/>
                </body>
              </worldbody>
            </mujoco>
            "#,
        );

        old.set_time(4.25);
        old.userdata_mut().copy_from_slice(&[10.0, 20.0, 30.0]);

        let set_joint = |data: &mut MjData<Box<MjModel>>, name: &str, qpos: &[f64], qvel: &[f64]| {
            let id = data.model().name_to_id(MjtObjBase::mjOBJ_JOINT, name).unwrap();
            let qadr = data.model().jnt_qposadr()[id] as usize;
            let dadr = data.model().jnt_dofadr()[id] as usize;
            data.qpos_mut()[qadr..qadr + qpos.len()].copy_from_slice(qpos);
            data.qvel_mut()[dadr..dadr + qvel.len()].copy_from_slice(qvel);
            data.qfrc_applied_mut()[dadr] = 7.5;
            data.qacc_warmstart_mut()[dadr] = -1.25;
        };

        set_joint(
            &mut old,
            "free_j",
            &[1.0, 2.0, 3.0, 0.0, 1.0, 0.0, 0.0],
            &[0.1, 0.2, 0.3, 0.4, 0.5, 0.6],
        );
        set_joint(&mut old, "hinge_j", &[1.2], &[-0.7]);
        set_joint(&mut old, "ball_j", &[0.5, 0.5, 0.5, 0.5], &[1.1, 2.2, 3.3]);
        set_joint(&mut old, "slide_j", &[0.42], &[0.99]);

        // Reorder bodies, insert a brand-new body at the front, shrink nuserdata,
        // and change `slide_j` from slide to hinge (so it should reset).
        let mut new = compile_data(
            r#"
            <mujoco>
              <size nuserdata="2"/>
              <worldbody>
                <body name="added_b" pos="9 9 9">
                  <joint name="added_j" type="hinge"/>
                  <geom type="sphere" size="0.1"/>
                </body>
                <body name="slide_b" pos="3 0 0">
                  <joint name="slide_j" type="hinge" axis="1 0 0"/>
                  <geom type="sphere" size="0.1"/>
                </body>
                <body name="ball_b" pos="2 0 0">
                  <joint name="ball_j" type="ball"/>
                  <geom type="sphere" size="0.1"/>
                </body>
                <body name="hinge_b" pos="1 0 0">
                  <joint name="hinge_j" type="hinge" axis="0 0 1"/>
                  <geom type="box" size="0.1 0.1 0.1"/>
                </body>
                <body name="free_b" pos="0 0 1">
                  <joint name="free_j" type="free"/>
                  <geom type="sphere" size="0.1"/>
                </body>
              </worldbody>
            </mujoco>
            "#,
        );

        transfer_state(&old, &mut new);

        assert_eq!(new.time(), 4.25);
        assert_eq!(new.userdata(), &[10.0, 20.0]);

        let get_joint = |data: &MjData<Box<MjModel>>, name: &str| {
            let id = data.model().name_to_id(MjtObjBase::mjOBJ_JOINT, name).unwrap();
            let (nq, nv) = joint_dims(data.model().jnt_type()[id]);
            let qadr = data.model().jnt_qposadr()[id] as usize;
            let dadr = data.model().jnt_dofadr()[id] as usize;
            (
                data.qpos()[qadr..qadr + nq].to_vec(),
                data.qvel()[dadr..dadr + nv].to_vec(),
                data.qfrc_applied()[dadr],
                data.qacc_warmstart()[dadr],
            )
        };

        assert_eq!(
            get_joint(&new, "free_j"),
            (
                vec![1.0, 2.0, 3.0, 0.0, 1.0, 0.0, 0.0],
                vec![0.1, 0.2, 0.3, 0.4, 0.5, 0.6],
                7.5,
                -1.25,
            )
        );
        assert_eq!(get_joint(&new, "hinge_j"), (vec![1.2], vec![-0.7], 7.5, -1.25));
        assert_eq!(
            get_joint(&new, "ball_j"),
            (vec![0.5, 0.5, 0.5, 0.5], vec![1.1, 2.2, 3.3], 7.5, -1.25)
        );
        // Type changed (slide -> hinge): must reset to defaults.
        assert_eq!(get_joint(&new, "slide_j"), (vec![0.0], vec![0.0], 0.0, 0.0));
        // Newly added joint: stays at default.
        assert_eq!(get_joint(&new, "added_j"), (vec![0.0], vec![0.0], 0.0, 0.0));
    }

    #[test]
    fn transfers_actuators_mocap_forces_and_equalities() {
        let mut old = compile_data(
            r#"
            <mujoco>
              <worldbody>
                <body name="target" mocap="true" pos="0 0 0">
                  <geom type="sphere" size="0.1"/>
                </body>
                <body name="arm" pos="0 0 1">
                  <joint name="j1" type="hinge"/>
                  <geom type="capsule" size="0.05 0.2"/>
                </body>
              </worldbody>
              <actuator>
                <general name="drive" joint="j1" dyntype="integrator"/>
              </actuator>
              <equality>
                <weld name="lock" body1="arm"/>
              </equality>
            </mujoco>
            "#,
        );

        let target_old = old.model().name_to_id(MjtObjBase::mjOBJ_BODY, "target").unwrap();
        let mocap_old = old.model().body_mocapid()[target_old] as usize;
        old.mocap_pos_mut()[mocap_old] = [1.5, -2.5, 3.5];
        old.mocap_quat_mut()[mocap_old] = [0.0, 0.0, 1.0, 0.0];

        let arm_old = old.model().name_to_id(MjtObjBase::mjOBJ_BODY, "arm").unwrap();
        old.xfrc_applied_mut()[arm_old] = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0];

        let act_old = old.model().name_to_id(MjtObjBase::mjOBJ_ACTUATOR, "drive").unwrap();
        let act_old_adr = old.model().actuator_actadr()[act_old] as usize;
        let ctrl_old_adr = old.model().actuator_ctrladr()[act_old] as usize;
        old.act_mut()[act_old_adr] = 0.77;
        old.ctrl_mut()[ctrl_old_adr] = -0.33;

        let eq_old = old.model().name_to_id(MjtObjBase::mjOBJ_EQUALITY, "lock").unwrap();
        old.eq_active_mut()[eq_old] = false;

        let mut new = compile_data(
            r#"
            <mujoco>
              <worldbody>
                <body name="extra" mocap="true" pos="5 5 5">
                  <geom type="sphere" size="0.1"/>
                </body>
                <body name="arm" pos="0 0 1">
                  <joint name="j1" type="hinge"/>
                  <geom type="capsule" size="0.05 0.2"/>
                </body>
                <body name="target" mocap="true" pos="0 0 0">
                  <geom type="sphere" size="0.1"/>
                </body>
              </worldbody>
              <actuator>
                <general name="drive" joint="j1" dyntype="integrator"/>
              </actuator>
              <equality>
                <weld name="lock" body1="arm"/>
              </equality>
            </mujoco>
            "#,
        );

        transfer_state(&old, &mut new);

        let target_new = new.model().name_to_id(MjtObjBase::mjOBJ_BODY, "target").unwrap();
        let mocap_new = new.model().body_mocapid()[target_new] as usize;
        assert_eq!(new.mocap_pos()[mocap_new], [1.5, -2.5, 3.5]);
        assert_eq!(new.mocap_quat()[mocap_new], [0.0, 0.0, 1.0, 0.0]);

        let arm_new = new.model().name_to_id(MjtObjBase::mjOBJ_BODY, "arm").unwrap();
        assert_eq!(new.xfrc_applied()[arm_new], [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]);

        let act_new = new.model().name_to_id(MjtObjBase::mjOBJ_ACTUATOR, "drive").unwrap();
        assert_eq!(new.act()[new.model().actuator_actadr()[act_new] as usize], 0.77);
        assert_eq!(new.ctrl()[new.model().actuator_ctrladr()[act_new] as usize], -0.33);

        let eq_new = new.model().name_to_id(MjtObjBase::mjOBJ_EQUALITY, "lock").unwrap();
        assert!(!new.eq_active()[eq_new]);
    }

    #[test]
    fn skips_unnamed_elements_cleanly() {
        let mut old = compile_data(
            r#"
            <mujoco>
              <worldbody>
                <body pos="0 0 1">
                  <freejoint/>
                  <geom type="sphere" size="0.1"/>
                </body>
              </worldbody>
            </mujoco>
            "#,
        );
        old.qpos_mut()[0] = 42.0;

        let mut new = compile_data(
            r#"
            <mujoco>
              <worldbody>
                <body pos="0 0 1">
                  <freejoint/>
                  <geom type="sphere" size="0.1"/>
                </body>
              </worldbody>
            </mujoco>
            "#,
        );

        transfer_state(&old, &mut new);
        assert_eq!(new.qpos()[0], 0.0);
    }
}
