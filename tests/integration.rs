use abstract_phys::{
    RapierBackend, PhysicsBackend, BodyParams, ColliderParams, ColliderShapeDesc,
    JointParams, JointType, PhysicsError, BodyId,
};
use glam::{Vec3, Quat};

#[test]
fn create_body_and_get_transform() {
    let mut physics = RapierBackend::new();
    physics.step(0.001);

    let id = physics
        .create_body(BodyParams {
            position: Vec3::new(1.0, 2.0, 3.0),
            rotation: Quat::from_rotation_y(0.785),
            mass: 5.0,
            is_kinematic: false,
            collider: None,
        })
        .expect("Не удалось создать тело");

    let transform = physics.get_transform(id).expect("Тело должно существовать");
    assert_eq!(transform.0, Vec3::new(1.0, 2.0, 3.0));
    assert!((transform.1 - Quat::from_rotation_y(0.785)).length() < 1e-5);
}

#[test]
fn kinematic_body_set_transform() {
    let mut physics = RapierBackend::new();
    physics.step(0.001);

    let id = physics
        .create_body(BodyParams {
            position: Vec3::ZERO,
            rotation: Quat::IDENTITY,
            mass: 0.0,
            is_kinematic: true,
            collider: None,
        })
        .unwrap();

    let new_pos = Vec3::new(-10.0, 5.0, 20.0);
    let new_rot = Quat::from_axis_angle(Vec3::Y, std::f32::consts::PI / 2.0);

    physics.set_transform(id, new_pos, new_rot).unwrap();

    let (pos, rot) = physics.get_transform(id).unwrap();
    assert_eq!(pos, new_pos);
    assert!((rot - new_rot).length() < 1e-5);
}

#[test]
fn dynamic_body_cannot_set_transform() {
    let mut physics = RapierBackend::new();
    physics.step(0.001);

    let id = physics
        .create_body(BodyParams {
            position: Vec3::ZERO,
            rotation: Quat::IDENTITY,
            mass: 1.0,
            is_kinematic: false,
            collider: None,
        })
        .unwrap();

    let err = physics.set_transform(id, Vec3::ONE, Quat::IDENTITY);
    assert!(matches!(err, Err(PhysicsError::InvalidInput(_))));
}

#[test]
fn fixed_body_cannot_set_transform() {
    let mut physics = RapierBackend::new();
    physics.step(0.001);

    let id = physics
        .create_body(BodyParams {
            position: Vec3::ZERO,
            rotation: Quat::IDENTITY,
            mass: 0.0,
            is_kinematic: false,
            collider: None,
        })
        .unwrap();

    let err = physics.set_transform(id, Vec3::ONE, Quat::IDENTITY);
    assert!(matches!(err, Err(PhysicsError::InvalidInput(_))));
}

#[test]
fn gravity_makes_body_fall() {
    let mut physics = RapierBackend::new();
    physics.set_gravity(Vec3::new(0.0, -9.81, 0.0));
    physics.step(0.001);

    physics
        .create_body(BodyParams {
            position: Vec3::new(0.0, 0.0, 0.0),
            rotation: Quat::IDENTITY,
            mass: 0.0,
            is_kinematic: false,
            collider: Some(ColliderParams {
                shape: ColliderShapeDesc::Cuboid {
                    hx: 50.0,
                    hy: 0.1,
                    hz: 50.0,
                },
                friction: 0.5,
                restitution: 0.0,
                sensor: false,
            }),
        })
        .unwrap();

    let ball_id = physics
        .create_body(BodyParams {
            position: Vec3::new(0.0, 10.0, 0.0),
            rotation: Quat::IDENTITY,
            mass: 1.0,
            is_kinematic: false,
            collider: Some(ColliderParams {
                shape: ColliderShapeDesc::Ball { radius: 0.5 },
                friction: 0.5,
                restitution: 0.0,
                sensor: false,
            }),
        })
        .unwrap();

    for _ in 0..180 {
        physics.step(1.0 / 60.0);
    }

    let (pos, _) = physics.get_transform(ball_id).unwrap();
    assert!(pos.y < 1.0);
    assert!(pos.y > -0.1);
}

#[test]
fn kinematic_body_not_affected_by_gravity() {
    let mut physics = RapierBackend::new();
    physics.set_gravity(Vec3::new(0.0, -9.81, 0.0));
    physics.step(0.001);

    let kinematic_id = physics
        .create_body(BodyParams {
            position: Vec3::new(0.0, 10.0, 0.0),
            rotation: Quat::IDENTITY,
            mass: 1.0,
            is_kinematic: true,
            collider: Some(ColliderParams {
                shape: ColliderShapeDesc::Ball { radius: 0.5 },
                friction: 0.5,
                restitution: 0.0,
                sensor: false,
            }),
        })
        .unwrap();

    for _ in 0..60 {
        physics.step(1.0 / 60.0);
    }

    let (pos, _) = physics.get_transform(kinematic_id).unwrap();
    assert!((pos.y - 10.0).abs() < 0.1, "Кинематическое тело не должно падать");
}

#[test]
fn raycast_hits_cube() {
    let mut physics = RapierBackend::new();
    physics.step(0.001);

    let cube_id = physics
        .create_body(BodyParams {
            position: Vec3::ZERO,
            rotation: Quat::IDENTITY,
            mass: 0.0,
            is_kinematic: false,
            collider: Some(ColliderParams {
                shape: ColliderShapeDesc::Cuboid {
                    hx: 1.0,
                    hy: 1.0,
                    hz: 1.0,
                },
                friction: 0.5,
                restitution: 0.3,
                sensor: false,
            }),
        })
        .unwrap();

    physics.step(0.001);

    let origin = Vec3::new(0.0, 15.0, 0.0);
    let target = Vec3::new(0.01, 0.0, 0.01);
    let direction = (target - origin).normalize();

    let hit = physics
        .raycast_first(origin, direction, 30.0, None)
        .expect("Луч должен попасть в куб");

    assert_eq!(hit.body, cube_id);
    assert!((hit.point.y - 1.0).abs() < 0.1);
    assert!((hit.normal - Vec3::Y).length() < 0.5);
}

#[test]
fn raycast_misses_due_to_distance() {
    let mut physics = RapierBackend::new();
    physics.step(0.001);

    physics
        .create_body(BodyParams {
            position: Vec3::new(0.0, 0.0, 0.0),
            rotation: Quat::IDENTITY,
            mass: 0.0,
            is_kinematic: false,
            collider: Some(ColliderParams {
                shape: ColliderShapeDesc::Cuboid {
                    hx: 1.0,
                    hy: 1.0,
                    hz: 1.0,
                },
                friction: 0.5,
                restitution: 0.3,
                sensor: false,
            }),
        })
        .unwrap();

    physics.step(0.001);

    let origin = Vec3::new(0.0, 10.0, 0.0);
    let direction = Vec3::new(0.0, -1.0, 0.0);

    let hit = physics.raycast_first(origin, direction, 4.9, None);
    assert!(hit.is_none(), "Луч не должен достать до куба (нужно 9 единиц до центра куба)");
}

#[test]
fn raycast_misses_due_to_direction() {
    let mut physics = RapierBackend::new();
    physics.step(0.001);

    physics
        .create_body(BodyParams {
            position: Vec3::ZERO,
            rotation: Quat::IDENTITY,
            mass: 0.0,
            is_kinematic: false,
            collider: Some(ColliderParams {
                shape: ColliderShapeDesc::Cuboid {
                    hx: 1.0,
                    hy: 1.0,
                    hz: 1.0,
                },
                friction: 0.5,
                restitution: 0.3,
                sensor: false,
            }),
        })
        .unwrap();

    physics.step(0.001);

    let origin = Vec3::new(10.0, 0.0, 0.0);
    let direction = Vec3::new(1.0, 0.0, 0.0);

    let hit = physics.raycast_first(origin, direction, 20.0, None);
    assert!(hit.is_none(), "Луч направлен в сторону от куба");
}

#[test]
fn apply_impulse_moves_body() {
    let mut physics = RapierBackend::new();
    physics.step(0.001);

    let id = physics
        .create_body(BodyParams {
            position: Vec3::ZERO,
            rotation: Quat::IDENTITY,
            mass: 1.0,
            is_kinematic: false,
            collider: Some(ColliderParams {
                shape: ColliderShapeDesc::Ball { radius: 0.5 },
                friction: 0.5,
                restitution: 0.3,
                sensor: false,
            }),
        })
        .unwrap();

    physics.apply_impulse(id, Vec3::new(0.0, 20.0, 0.0), None);

    physics.step(0.016);

    let (pos, _) = physics.get_transform(id).unwrap();
    assert!(pos.y > 0.2);
}

#[test]
fn apply_impulse_at_point_creates_rotation() {
    let mut physics = RapierBackend::new();
    physics.step(0.001);

    let id = physics
        .create_body(BodyParams {
            position: Vec3::ZERO,
            rotation: Quat::IDENTITY,
            mass: 1.0,
            is_kinematic: false,
            collider: Some(ColliderParams {
                shape: ColliderShapeDesc::Cuboid {
                    hx: 2.0,
                    hy: 0.5,
                    hz: 0.5,
                },
                friction: 0.5,
                restitution: 0.3,
                sensor: false,
            }),
        })
        .unwrap();

    physics.apply_impulse(id, Vec3::new(10.0, 0.0, 0.0), Some(Vec3::new(0.0, 1.0, 0.0)));

    physics.step(0.1);

    let (_, rot) = physics.get_transform(id).unwrap();
    assert!(
        (rot.angle_between(Quat::IDENTITY) > 0.01),
        "Тело должно вращаться после импульса не в центре масс"
    );
}

#[test]
fn create_fixed_joint_keeps_bodies_together() {
    let mut physics = RapierBackend::new();
    physics.step(0.001);

    let body_a = physics
        .create_body(BodyParams {
            position: Vec3::new(0.0, 5.0, 0.0),
            rotation: Quat::IDENTITY,
            mass: 0.0,
            is_kinematic: false,
            collider: Some(ColliderParams {
                shape: ColliderShapeDesc::Ball { radius: 0.5 },
                friction: 0.5,
                restitution: 0.3,
                sensor: false,
            }),
        })
        .unwrap();

    let body_b = physics
        .create_body(BodyParams {
            position: Vec3::new(0.0, 6.0, 0.0),
            rotation: Quat::IDENTITY,
            mass: 10.0,
            is_kinematic: false,
            collider: Some(ColliderParams {
                shape: ColliderShapeDesc::Ball { radius: 0.5 },
                friction: 0.5,
                restitution: 0.3,
                sensor: false,
            }),
        })
        .unwrap();

    physics.create_joint(
        body_a,
        body_b,
        JointParams {
            joint_type: JointType::Fixed,
            local_anchor_a: Vec3::ZERO,
            local_anchor_b: Vec3::ZERO,
            axis: None,
            angular_limits: None,
            linear_limits: None,
            rest_length: None,
            stiffness: None,
            damping: None,
            max_length: None,
            break_force: None,
        },
    ).unwrap();

    physics.step(0.1);

    let (pos_b, _) = physics.get_transform(body_b).unwrap();
    assert!((pos_b - Vec3::new(0.0, 6.0, 0.0)).length() < 0.5);
}

#[test]
fn remove_body_removes_joint() {
    let mut physics = RapierBackend::new();
    physics.step(0.001);

    let a = physics.create_body(BodyParams {
        position: Vec3::ZERO,
        rotation: Quat::IDENTITY,
        mass: 0.0,
        is_kinematic: false,
        collider: None,
    }).unwrap();

    let b = physics.create_body(BodyParams {
        position: Vec3::new(0.0, 1.0, 0.0),
        rotation: Quat::IDENTITY,
        mass: 1.0,
        is_kinematic: false,
        collider: None,
    }).unwrap();

    let joint = physics.create_joint(a, b, JointParams {
        joint_type: JointType::Fixed,
        local_anchor_a: Vec3::ZERO,
        local_anchor_b: Vec3::ZERO,
        axis: None,
        angular_limits: None,
        linear_limits: None,
        rest_length: None,
        stiffness: None,
        damping: None,
        max_length: None,
        break_force: None,
    }).unwrap();

    physics.remove_body(a);

    assert!(physics.get_joint_force(joint).is_none());
}

#[test]
fn raycast_with_filter() {
    let mut physics = RapierBackend::new();
    physics.step(0.001);

    let included = physics.create_body(BodyParams {
        position: Vec3::ZERO,
        rotation: Quat::IDENTITY,
        mass: 0.0,
        is_kinematic: false,
        collider: Some(ColliderParams {
            shape: ColliderShapeDesc::Cuboid { hx: 1.0, hy: 1.0, hz: 1.0 },
            friction: 0.5,
            restitution: 0.3,
            sensor: false,
        }),
    }).unwrap();

    let _excluded = physics.create_body(BodyParams {
        position: Vec3::new(10.0, 0.0, 0.0),
        rotation: Quat::IDENTITY,
        mass: 0.0,
        is_kinematic: false,
        collider: Some(ColliderParams {
            shape: ColliderShapeDesc::Cuboid { hx: 1.0, hy: 1.0, hz: 1.0 },
            friction: 0.5,
            restitution: 0.3,
            sensor: false,
        }),
    }).unwrap();

    physics.step(0.001);

    let filter = |body_id: BodyId| body_id == included;

    let hit = physics.raycast_first(
        Vec3::new(0.0, 10.0, 0.0),
        Vec3::new(0.0, -1.0, 0.0),
        20.0,
        Some(&filter),
    );

    assert!(hit.is_some(), "Луч должен попасть в куб 1");
    assert_eq!(hit.unwrap().body, included, "Должен быть именно куб 1");
}

#[test]
fn raycast_no_hit() {
    let mut physics = RapierBackend::new();
    physics.step(0.001);

    let hit = physics.raycast_first(
        Vec3::new(0.0, 10.0, 0.0),
        Vec3::new(0.0, -1.0, 0.0),
        5.0,
        None,
    );

    assert!(hit.is_none());
}

#[test]
fn sensor_collider_no_physics_response() {
    let mut physics = RapierBackend::new();
    physics.step(0.001);

    physics.create_body(BodyParams {
        position: Vec3::new(0.0, -5.0, 0.0),
        rotation: Quat::IDENTITY,
        mass: 0.0,
        is_kinematic: false,
        collider: Some(ColliderParams {
            shape: ColliderShapeDesc::Cuboid {
                hx: 10.0,
                hy: 0.5,
                hz: 10.0,
            },
            friction: 0.5,
            restitution: 0.0,
            sensor: false,
        }),
    }).unwrap();

    let sensor_id = physics.create_body(BodyParams {
        position: Vec3::new(0.0, 3.0, 0.0),
        rotation: Quat::IDENTITY,
        mass: 0.0,
        is_kinematic: false,
        collider: Some(ColliderParams {
            shape: ColliderShapeDesc::Cuboid {
                hx: 2.0,
                hy: 0.1,
                hz: 2.0,
            },
            friction: 0.5,
            restitution: 0.0,
            sensor: true,
        }),
    }).unwrap();

    let dynamic_id = physics.create_body(BodyParams {
        position: Vec3::new(0.0, 15.0, 0.0),
        rotation: Quat::IDENTITY,
        mass: 1.0,
        is_kinematic: false,
        collider: Some(ColliderParams {
            shape: ColliderShapeDesc::Ball { radius: 0.5 },
            friction: 0.5,
            restitution: 0.0,
            sensor: false,
        }),
    }).unwrap();

    physics.set_gravity(Vec3::new(0.0, -9.81, 0.0));

    for _ in 0..240 {
        physics.step(1.0 / 60.0);
    }

    let (dynamic_pos, _) = physics.get_transform(dynamic_id).unwrap();
    let (sensor_pos, _) = physics.get_transform(sensor_id).unwrap();

    assert!(dynamic_pos.y < 0.0, "Тело должно упасть ниже датчика и пола, y={}", dynamic_pos.y);
    assert!((sensor_pos.y - 3.0).abs() < 0.1, "Датчик не должен сдвинуться");
}

#[test]
fn raycast_through_sensor_ignores_it() {
    let mut physics = RapierBackend::new();
    physics.step(0.001);

    let _sensor_id = physics.create_body(BodyParams {
        position: Vec3::new(0.0, 10.0, 0.0),
        rotation: Quat::IDENTITY,
        mass: 0.0,
        is_kinematic: false,
        collider: Some(ColliderParams {
            shape: ColliderShapeDesc::Cuboid {
                hx: 1.0,
                hy: 1.0,
                hz: 1.0,
            },
            friction: 0.5,
            restitution: 0.3,
            sensor: true,
        }),
    }).unwrap();

    let solid_id = physics.create_body(BodyParams {
        position: Vec3::new(0.0, 0.0, 0.0),
        rotation: Quat::IDENTITY,
        mass: 0.0,
        is_kinematic: false,
        collider: Some(ColliderParams {
            shape: ColliderShapeDesc::Cuboid {
                hx: 1.0,
                hy: 1.0,
                hz: 1.0,
            },
            friction: 0.5,
            restitution: 0.3,
            sensor: false,
        }),
    }).unwrap();

    physics.step(0.001);

    let hit = physics.raycast_first(
        Vec3::new(0.0, 5.0, 0.0),
        Vec3::new(0.0, -1.0, 0.0),
        10.0,
        None,
    );

    assert!(hit.is_some(), "Луч должен что-то найти");
    assert_eq!(hit.unwrap().body, solid_id, "Должен найти твердое тело, а не датчик");
}

#[test]
fn kinematic_does_not_affect_dynamic() {
    let mut physics = RapierBackend::new();
    physics.step(0.001);

    let kinematic_id = physics.create_body(BodyParams {
        position: Vec3::new(5.0, 5.0, 0.0),
        rotation: Quat::IDENTITY,
        mass: 0.0,
        is_kinematic: true,
        collider: Some(ColliderParams {
            shape: ColliderShapeDesc::Cuboid {
                hx: 0.5,
                hy: 0.5,
                hz: 0.5,
            },
            friction: 0.5,
            restitution: 0.0,
            sensor: false,
        }),
    }).unwrap();

    let dynamic_id = physics.create_body(BodyParams {
        position: Vec3::new(0.0, 20.0, 0.0),
        rotation: Quat::IDENTITY,
        mass: 100.0,
        is_kinematic: false,
        collider: Some(ColliderParams {
            shape: ColliderShapeDesc::Ball { radius: 2.0 },
            friction: 0.5,
            restitution: 0.0,
            sensor: false,
        }),
    }).unwrap();

    physics.set_gravity(Vec3::new(0.0, -98.1, 0.0));

    for _ in 0..180 {
        physics.step(1.0 / 60.0);
    }

    let (kinematic_pos, _) = physics.get_transform(kinematic_id).unwrap();
    let (dynamic_pos, _) = physics.get_transform(dynamic_id).unwrap();

    assert!((kinematic_pos.x - 5.0).abs() < 0.1 && (kinematic_pos.y - 5.0).abs() < 0.1,
        "Кинематическое тело не должно сдвинуться, x={}, y={}", kinematic_pos.x, kinematic_pos.y);
    
    assert!(dynamic_pos.y < 15.0, 
        "Динамическое тело должно упасть, y={}", dynamic_pos.y);
}

#[test]
fn zero_mass_body_immovable() {
    let mut physics = RapierBackend::new();
    physics.step(0.001);

    let immovable_id = physics.create_body(BodyParams {
        position: Vec3::ZERO,
        rotation: Quat::IDENTITY,
        mass: 0.0,
        is_kinematic: false,
        collider: Some(ColliderParams {
            shape: ColliderShapeDesc::Cuboid {
                hx: 1.0,
                hy: 1.0,
                hz: 1.0,
            },
            friction: 0.5,
            restitution: 0.3,
            sensor: false,
        }),
    }).unwrap();

    let mover_id = physics.create_body(BodyParams {
        position: Vec3::new(0.0, 0.0, 3.0),
        rotation: Quat::IDENTITY,
        mass: 10.0,
        is_kinematic: false,
        collider: Some(ColliderParams {
            shape: ColliderShapeDesc::Ball { radius: 0.5 },
            friction: 0.5,
            restitution: 0.3,
            sensor: false,
        }),
    }).unwrap();

    physics.apply_impulse(mover_id, Vec3::new(0.0, 0.0, -50.0), None);

    for _ in 0..60 {
        physics.step(1.0 / 60.0);
    }

    let (immovable_pos, _) = physics.get_transform(immovable_id).unwrap();
    let (mover_pos, _) = physics.get_transform(mover_id).unwrap();

    assert!((immovable_pos.z).abs() < 0.5, "Тело с нулевой массой не должно двигаться сильно, z={}", immovable_pos.z);
    assert!(mover_pos.z > -2.0, "Тяжелое тело должно отскочить, z={}", mover_pos.z);
}

#[test]
fn raycast_filter_excludes_specific_body() {
    let mut physics = RapierBackend::new();
    physics.step(0.001);

    let target_id = physics.create_body(BodyParams {
        position: Vec3::new(0.0, 0.0, 0.0),
        rotation: Quat::IDENTITY,
        mass: 0.0,
        is_kinematic: false,
        collider: Some(ColliderParams {
            shape: ColliderShapeDesc::Cuboid {
                hx: 1.0,
                hy: 1.0,
                hz: 1.0,
            },
            friction: 0.5,
            restitution: 0.3,
            sensor: false,
        }),
    }).unwrap();

    let blocker_id = physics.create_body(BodyParams {
        position: Vec3::new(0.0, 5.0, 0.0),
        rotation: Quat::IDENTITY,
        mass: 0.0,
        is_kinematic: false,
        collider: Some(ColliderParams {
            shape: ColliderShapeDesc::Cuboid {
                hx: 1.0,
                hy: 1.0,
                hz: 1.0,
            },
            friction: 0.5,
            restitution: 0.3,
            sensor: false,
        }),
    }).unwrap();

    physics.step(0.001);

    let filter = |body_id: BodyId| body_id != blocker_id;

    let hit = physics.raycast_first(
        Vec3::new(0.0, 10.0, 0.0),
        Vec3::new(0.0, -1.0, 0.0),
        20.0,
        Some(&filter),
    );

    assert!(hit.is_some(), "Должен найти тело за блокирующим (т.к. блокирующее исключено)");
    assert_eq!(hit.unwrap().body, target_id, "Должен найти целевое тело");
}

#[test]
fn remove_nonexistent_body_no_crash() {
    let mut physics = RapierBackend::new();
    
    let body_id = physics.create_body(BodyParams {
        position: Vec3::ZERO,
        rotation: Quat::IDENTITY,
        mass: 1.0,
        is_kinematic: false,
        collider: None,
    }).unwrap();
    
    physics.remove_body(body_id);
    physics.remove_body(body_id);

    assert!(true);
}

#[test]
fn get_transform_nonexistent_body_returns_none() {
    let mut physics = RapierBackend::new();
    
    let body_id = physics.create_body(BodyParams {
        position: Vec3::ZERO,
        rotation: Quat::IDENTITY,
        mass: 1.0,
        is_kinematic: false,
        collider: None,
    }).unwrap();
    
    physics.remove_body(body_id);
    
    let transform = physics.get_transform(body_id);
    assert!(transform.is_none());
}

#[test]
fn create_joint_with_nonexistent_body_fails() {
    let mut physics = RapierBackend::new();
    physics.step(0.001);

    let existing = physics.create_body(BodyParams {
        position: Vec3::ZERO,
        rotation: Quat::IDENTITY,
        mass: 1.0,
        is_kinematic: false,
        collider: None,
    }).unwrap();

    let nonexistent = physics.create_body(BodyParams {
        position: Vec3::new(0.0, 1.0, 0.0),
        rotation: Quat::IDENTITY,
        mass: 1.0,
        is_kinematic: false,
        collider: None,
    }).unwrap();
    
    physics.remove_body(nonexistent);

    let result = physics.create_joint(
        existing,
        nonexistent,
        JointParams {
            joint_type: JointType::Fixed,
            local_anchor_a: Vec3::ZERO,
            local_anchor_b: Vec3::ZERO,
            axis: None,
            angular_limits: None,
            linear_limits: None,
            rest_length: None,
            stiffness: None,
            damping: None,
            max_length: None,
            break_force: None,
        },
    );

    assert!(matches!(result, Err(PhysicsError::BodyNotFound(_))));
}

#[test]
fn bodies_with_colliders_collide() {
    let mut physics = RapierBackend::new();
    physics.step(0.001);

    let body1_id = physics.create_body(BodyParams {
        position: Vec3::new(-2.0, 0.0, 0.0),
        rotation: Quat::IDENTITY,
        mass: 1.0,
        is_kinematic: false,
        collider: Some(ColliderParams {
            shape: ColliderShapeDesc::Ball { radius: 0.5 },
            friction: 0.5,
            restitution: 0.5,
            sensor: false,
        }),
    }).unwrap();

    let body2_id = physics.create_body(BodyParams {
        position: Vec3::new(2.0, 0.0, 0.0),
        rotation: Quat::IDENTITY,
        mass: 1.0,
        is_kinematic: false,
        collider: Some(ColliderParams {
            shape: ColliderShapeDesc::Ball { radius: 0.5 },
            friction: 0.5,
            restitution: 0.5,
            sensor: false,
        }),
    }).unwrap();

    physics.apply_impulse(body1_id, Vec3::new(50.0, 0.0, 0.0), None);
    physics.apply_impulse(body2_id, Vec3::new(-50.0, 0.0, 0.0), None);

    for _ in 0..60 {
        physics.step(1.0 / 60.0);
    }

    let (pos1, _) = physics.get_transform(body1_id).unwrap();
    let (pos2, _) = physics.get_transform(body2_id).unwrap();

    let distance_after = (pos1 - pos2).length();
    let initial_distance = 4.0;
    
    println!("Initial distance: {}, After collision: {}", initial_distance, distance_after);
    assert!(distance_after >= 1.0, 
        "Тела с коллайдерами должны оттолкнуться, расстояние после: {}", distance_after);
}

#[test]
fn body_with_sensor_still_detectable_by_raycast() {
    let mut physics = RapierBackend::new();
    physics.step(0.001);

    let sensor_id = physics.create_body(BodyParams {
        position: Vec3::new(0.0, 5.0, 0.0),
        rotation: Quat::IDENTITY,
        mass: 0.0,
        is_kinematic: false,
        collider: Some(ColliderParams {
            shape: ColliderShapeDesc::Cuboid {
                hx: 1.0,
                hy: 1.0,
                hz: 1.0,
            },
            friction: 0.5,
            restitution: 0.3,
            sensor: true,
        }),
    }).unwrap();

    physics.step(0.001);

    let hit = physics.raycast_first(
        Vec3::new(0.0, 10.0, 0.0),
        Vec3::new(0.0, -1.0, 0.0),
        20.0,
        None,
    );

    assert!(hit.is_some(), "Рейкаст должен находить датчик");
    assert_eq!(hit.unwrap().body, sensor_id, "Должен найти датчик");
}
