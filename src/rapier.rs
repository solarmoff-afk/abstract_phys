use rapier3d::prelude::*;
use rapier3d::geometry::BroadPhaseMultiSap;
use glam::{Vec3, Quat};
use std::collections::HashMap;
use rapier3d::math::{Real, Vector};
use rapier3d::na::{Quaternion, UnitQuaternion, Translation3, Isometry3};

use crate::types::*;
use crate::errors::PhysicsError;
use crate::PhysicsBackend;

/// Конкретная реализация физики на Rapier
/// Как использовать:
/// - создайте: let mut physics = RapierBackend::new();
/// - настройте гравитацию: physics.set_gravity(Vec3::new(0.0, -9.81, 0.0));
/// - создавайте тела, соединения, делай рейкасты, step каждый кадр
pub struct RapierBackend {
    rigid_body_set: RigidBodySet,
    collider_set: ColliderSet,
    impulse_joint_set: ImpulseJointSet,
    multibody_joint_set: MultibodyJointSet,
    integration_parameters: IntegrationParameters,
    physics_pipeline: PhysicsPipeline,
    query_pipeline: QueryPipeline,
    island_manager: IslandManager,
    broad_phase: Box<dyn BroadPhase>,
    narrow_phase: NarrowPhase,
    ccd_solver: CCDSolver,
    gravity: Vector<Real>,
    next_body_id: u64,
    next_joint_id: u64,
    body_id_to_handle: HashMap<BodyId, RigidBodyHandle>,
    handle_to_body_id: HashMap<RigidBodyHandle, BodyId>,
    joint_id_to_handle: HashMap<JointId, ImpulseJointHandle>,
}

impl RapierBackend {
    /// Создаёт новый физический мир, начальная точка
    pub fn new() -> Self {
        Self {
            rigid_body_set: RigidBodySet::new(),
            collider_set: ColliderSet::new(),
            impulse_joint_set: ImpulseJointSet::new(),
            multibody_joint_set: MultibodyJointSet::new(),
            integration_parameters: IntegrationParameters::default(),
            physics_pipeline: PhysicsPipeline::new(),
            query_pipeline: QueryPipeline::new(),
            island_manager: IslandManager::new(),
            broad_phase: Box::new(BroadPhaseMultiSap::new()),
            narrow_phase: NarrowPhase::new(),
            ccd_solver: CCDSolver::new(),
            gravity: vector![0.0, -9.81, 0.0],
            next_body_id: 1,
            next_joint_id: 1,
            body_id_to_handle: HashMap::new(),
            handle_to_body_id: HashMap::new(),
            joint_id_to_handle: HashMap::new(),
        }
    }
}

impl PhysicsBackend for RapierBackend {
    fn step(&mut self, dt: f32) {
        self.integration_parameters.dt = dt.max(0.0001);

        self.physics_pipeline.step(
            &self.gravity,
            &self.integration_parameters,
            &mut self.island_manager,
            &mut *self.broad_phase,
            &mut self.narrow_phase,
            &mut self.rigid_body_set,
            &mut self.collider_set,
            &mut self.impulse_joint_set,
            &mut self.multibody_joint_set,
            &mut self.ccd_solver,
            Some(&mut self.query_pipeline),
            &(),
            &(),
        );

        self.query_pipeline.update(&self.collider_set);
    }

    fn set_gravity(&mut self, gravity: Vec3) {
        self.gravity = vector![gravity.x, gravity.y, gravity.z];
    }

    fn create_body(&mut self, params: BodyParams) -> Result<BodyId, PhysicsError> {
        let body_type = if params.is_kinematic {
            RigidBodyType::KinematicPositionBased
        } else if params.mass > 0.0 {
            RigidBodyType::Dynamic
        } else {
            RigidBodyType::Fixed
        };

        let translation = Translation3::new(params.position.x, params.position.y, params.position.z);
        let rotation = UnitQuaternion::new_normalize(Quaternion::new(
            params.rotation.w,
            params.rotation.x,
            params.rotation.y,
            params.rotation.z,
        ));
        let position = Isometry3::from_parts(translation, rotation);

        let mut builder = RigidBodyBuilder::new(body_type).position(position);
        if body_type == RigidBodyType::Dynamic && params.mass > 0.0 {
            builder = builder.additional_mass(params.mass.max(0.01));
        }

        let rigid_handle = self.rigid_body_set.insert(builder.build());
        let id = BodyId(self.next_body_id);
        self.next_body_id += 1;
        self.body_id_to_handle.insert(id, rigid_handle);
        self.handle_to_body_id.insert(rigid_handle, id);

        if let Some(coll) = &params.collider {
            let shape_builder = match coll.shape {
                ColliderShapeDesc::Cuboid { hx, hy, hz } => ColliderBuilder::cuboid(hx, hy, hz),
                ColliderShapeDesc::Ball { radius } => ColliderBuilder::ball(radius),
                ColliderShapeDesc::Capsule { half_height, radius } => ColliderBuilder::capsule_y(half_height, radius),
            };

            let collider_builder = shape_builder
                .friction(coll.friction)
                .restitution(coll.restitution)
                .sensor(coll.sensor);

            let _collider_handle = self.collider_set.insert_with_parent(
                collider_builder.build(),
                rigid_handle,
                &mut self.rigid_body_set,
            );

        } 

        Ok(id)
    }

    fn remove_body(&mut self, id: BodyId) {
        if let Some(handle) = self.body_id_to_handle.remove(&id) {
            self.handle_to_body_id.remove(&handle);
            self.rigid_body_set.remove(
                handle,
                &mut self.island_manager,
                &mut self.collider_set,
                &mut self.impulse_joint_set,
                &mut self.multibody_joint_set,
                true,
            );
        }
    }

    fn get_transform(&self, id: BodyId) -> Option<(Vec3, Quat)> {
        self.body_id_to_handle.get(&id)
            .and_then(|&h| self.rigid_body_set.get(h))
            .map(|rb| {
                let pos = rb.translation();
                let rot = rb.rotation();
                (
                    Vec3::new(pos.x, pos.y, pos.z),
                    Quat::from_xyzw(rot.i, rot.j, rot.k, rot.w),
                )
            })
    }

    fn set_transform(&mut self, id: BodyId, pos: Vec3, rot: Quat) -> Result<(), PhysicsError> {
        let handle = self.body_id_to_handle.get(&id).ok_or(PhysicsError::BodyNotFound(id))?;
        let rb = self.rigid_body_set.get_mut(*handle).ok_or(PhysicsError::BodyNotFound(id))?;
        
        if !rb.is_kinematic() {
            return Err(PhysicsError::InvalidInput("set_transform только для kinematic".into()));
        }

        let translation = Translation3::new(pos.x, pos.y, pos.z);
        let rotation = UnitQuaternion::new_normalize(Quaternion::new(rot.w, rot.x, rot.y, rot.z));
        let isom = Isometry3::from_parts(translation, rotation);
        rb.set_position(isom, true);
        Ok(())
    }

    fn create_joint(&mut self, a: BodyId, b: BodyId, params: JointParams) -> Result<JointId, PhysicsError> {
        let ha = self.body_id_to_handle.get(&a).ok_or(PhysicsError::BodyNotFound(a))?;
        let hb = self.body_id_to_handle.get(&b).ok_or(PhysicsError::BodyNotFound(b))?;
        
        let joint_params = match params.joint_type {
            JointType::Fixed => {
                let local_frame1 = Isometry3::translation(params.local_anchor_a.x, params.local_anchor_a.y, params.local_anchor_a.z);
                
                let local_frame2 = Isometry3::translation(
                    params.local_anchor_b.x, params.local_anchor_b.y, params.local_anchor_b.z
                );
                let mut j = GenericJoint::new(JointAxesMask::LOCKED_FIXED_AXES);
                
                j.set_local_frame1(local_frame1);
                j.set_local_frame2(local_frame2);

                j
            }

            JointType::Revolute => {
                let axis = params.axis.ok_or(PhysicsError::InvalidInput("Revolute требует axis".into()))?;
                let axis = UnitVector::new_normalize(vector![axis.x, axis.y, axis.z]);
                let mut j = RevoluteJoint::new(axis);
                
                if let Some((min, max)) = params.angular_limits {
                    j.set_limits([min, max]);
                }
                
                j.into()
            }

            JointType::Prismatic => {
                let axis = params.axis.ok_or(PhysicsError::InvalidInput("Prismatic требует axis".into()))?;
                let axis = UnitVector::new_normalize(vector![axis.x, axis.y, axis.z]);
                let mut j = PrismaticJoint::new(axis);
                
                if let Some((min, max)) = params.linear_limits {
                    j.set_limits([min, max]);
                }
                
                j.into()
            }

            JointType::Spherical => SphericalJoint::new().into(),
            
            JointType::Distance => {
                let local_frame1 = Isometry3::translation(params.local_anchor_a.x, params.local_anchor_a.y, params.local_anchor_a.z);
                let local_frame2 = Isometry3::translation(params.local_anchor_b.x, params.local_anchor_b.y, params.local_anchor_b.z);
                
                let mut j = GenericJoint::new(JointAxesMask::LOCKED_FIXED_AXES);
                j.set_local_frame1(local_frame1);
                j.set_local_frame2(local_frame2);
                
                // Для Distance используем только фиксированное расстояние
                // Пружины не поддерживаем в Rapier 0.22.0
                j
            }
            
            JointType::Spring => {
                let local_frame1 = Isometry3::translation(params.local_anchor_a.x, params.local_anchor_a.y, params.local_anchor_a.z);
                let local_frame2 = Isometry3::translation(params.local_anchor_b.x, params.local_anchor_b.y, params.local_anchor_b.z);
                
                let mut j = GenericJoint::new(JointAxesMask::LOCKED_FIXED_AXES);
                j.set_local_frame1(local_frame1);
                j.set_local_frame2(local_frame2);
                
                // Пружины не поддерживаются напрямую в Rapier 0.22.0
                // Используем фиксированное соединение как базовое
                j
            }
            
            JointType::Rope => {
                let local_frame1 = Isometry3::translation(params.local_anchor_a.x, params.local_anchor_a.y, params.local_anchor_a.z);
                let local_frame2 = Isometry3::translation(params.local_anchor_b.x, params.local_anchor_b.y, params.local_anchor_b.z);
                
                let mut j = GenericJoint::new(JointAxesMask::LOCKED_FIXED_AXES);
                j.set_local_frame1(local_frame1);
                j.set_local_frame2(local_frame2);
                
                // Веревка - ограничение на максимальное расстояние
                // В Rapier нет прямой поддержки, используем фиксированное
                j
            }
            
            _ => return Err(PhysicsError::InvalidInput("Тип соединения не поддерживается".into())),
        };

        let handle = self.impulse_joint_set.insert(
            *ha,
            *hb,
            joint_params,
            true
        );

        let id = JointId(self.next_joint_id);
        self.next_joint_id += 1;
        self.joint_id_to_handle.insert(id, handle);

        Ok(id)
    }

    fn remove_joint(&mut self, id: JointId) {
        if let Some(handle) = self.joint_id_to_handle.remove(&id) {
            self.impulse_joint_set.remove(handle, true);
        }
    }

    fn get_joint_force(&self, id: JointId) -> Option<Vec3> {
        self.joint_id_to_handle.get(&id)
            .and_then(|&h| self.impulse_joint_set.get(h))
            .map(|j| {
                let imp = j.impulses;
                Vec3::new(imp[0], imp[1], imp[2])
            })
    }

    fn raycast_first(
    &self,
    origin: Vec3,
    direction: Vec3,
    max_distance: f32,
    filter: Option<&dyn Fn(BodyId) -> bool>,
) -> Option<RaycastHit> {
    let dir = direction.normalize_or_zero();
    if dir.length_squared() < 1e-6 {
        return None;
    }

    let ray = Ray::new(point![origin.x, origin.y, origin.z], vector![dir.x, dir.y, dir.z]);

    let query_filter = QueryFilter::default();
    
    if let Some(filter_fn) = filter {
        let mut result: Option<(ColliderHandle, f32)> = None;
        
        self.query_pipeline.intersections_with_ray(
            &self.rigid_body_set,
            &self.collider_set,
            &ray,
            max_distance,
            true,
            QueryFilter::default(),
            |handle, intersection| {
                if let Some(body_id) = self.collider_set.get(handle)
                    .and_then(|c| c.parent())
                    .and_then(|h| self.handle_to_body_id.get(&h))
                    .copied()
                {
                    if filter_fn(body_id) {
                        result = Some((handle, intersection.time_of_impact));
                        return false;
                    }
                }

                true
            },
        );
        
        if let Some((handle, toi)) = result {
            let hit_point = ray.point_at(toi);
            let body_id = self.collider_set.get(handle)
                .and_then(|c| c.parent())
                .and_then(|h| self.handle_to_body_id.get(&h))
                .copied()
                .unwrap_or(BodyId(0));
                
            return Some(RaycastHit {
                body: body_id,
                point: Vec3::new(hit_point.x, hit_point.y, hit_point.z),
                normal: Vec3::Y,
                distance: toi,
            });
        }

        return None;
    }

    let toi_opt = self.query_pipeline.cast_ray(
        &self.rigid_body_set,
        &self.collider_set,
        &ray,
        max_distance,
        true,
        query_filter,
    );

    if let Some((handle, toi)) = toi_opt {
        let hit_point = ray.point_at(toi);

        let body_id = self.collider_set.get(handle)
            .and_then(|c| c.parent())
            .and_then(|h| self.handle_to_body_id.get(&h))
            .copied()
            .unwrap_or(BodyId(0));

        return Some(RaycastHit {
            body: body_id,
            point: Vec3::new(hit_point.x, hit_point.y, hit_point.z),
            normal: Vec3::Y,
            distance: toi,
        });
    }

    None
}

    fn raycast_all(
        &self,
        origin: Vec3,
        direction: Vec3,
        max_distance: f32,
        filter: Option<&dyn Fn(BodyId) -> bool>,
    ) -> Vec<RaycastHit> {
        self.raycast_first(origin, direction, max_distance, filter)
            .map(|hit| vec![hit])
            .unwrap_or_default()
    }

    fn apply_impulse(&mut self, body: BodyId, impulse: Vec3, at_point: Option<Vec3>) {
        if let Some(&handle) = self.body_id_to_handle.get(&body) {
            if let Some(rb) = self.rigid_body_set.get_mut(handle) {
                let imp = vector![impulse.x, impulse.y, impulse.z];
                
                if let Some(at) = at_point {
                    rb.apply_impulse_at_point(imp, point![at.x, at.y, at.z], true);
                } else {
                    rb.apply_impulse(imp, true);
                }
            }
        }
    }
}

impl Default for RapierBackend {
    fn default() -> Self {
        Self::new()
    }
}
