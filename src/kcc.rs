use core::{fmt::Debug, time::Duration};
use std::sync::Arc;

use avian3d::{character_controller::move_and_slide::MoveHitData, parry::shape::SharedShape};
use bevy_ecs::{
    intern::Interned,
    query::QueryData,
    relationship::RelationshipSourceCollection,
    schedule::ScheduleLabel,
    system::lifetimeless::{Read, Write},
};
use bevy_math::Affine3A;
use tracing::{error, warn};

use crate::{
    CharacterControllerDerivedProps, CharacterControllerOutput, CharacterControllerState,
    CharacterLook, CraneOutput, CranePhase, CraneState, CraneSupport, MantleOutput, MantleState,
    TraversalCandidate, TraversalKind, TraversalProbe, input::AccumulatedInput, prelude::*,
};

const STEP_CROSSING_GRACE_TICKS: f32 = 4.0;

pub struct AhoyKccPlugin {
    pub schedule: Interned<dyn ScheduleLabel>,
}

impl Plugin for AhoyKccPlugin {
    fn build(&self, app: &mut App) {
        app.add_systems(self.schedule, run_kcc.in_set(AhoySystems::MoveCharacters))
            .add_systems(Update, (spin_character_look,))
            .add_systems(PreUpdate, setup_collider);
    }
}

#[derive(Component, Debug)]
struct CharacterControllerDone;

fn setup_collider(
    mut commands: Commands,
    mut kccs: Query<
        (
            Entity,
            &mut CharacterController,
            &mut CharacterControllerDerivedProps,
            &RigidBodyColliders,
        ),
        Without<CharacterControllerDone>,
    >,
    colliders: Query<&Collider>,
) {
    for (entity, mut cfg, mut derived, collider_entities) in kccs.iter_mut() {
        if collider_entities.len() > 1 {
            warn!(
                "A CharacterController is expected to only have one collider, but found more. Picking the first one. This will probably be an arbitrary collider you didn't expect."
            );
        }
        // Relationships are guaranteed to not be empty
        let collider_entity = collider_entities[0];
        let Ok(collider) = colliders.get(collider_entity) else {
            error!(
                "Failed to set up collider for KCC: failed to query collider. Is it `Disabled`?"
            );
            return;
        };
        cfg.filter.excluded_entities.add(collider_entity);

        let standing_aabb = collider.aabb(default(), Rotation::default());
        let standing_height = standing_aabb.max.y - standing_aabb.min.y;

        derived.standing_collider = collider.clone();

        derived.crouching_collider = make_crouching_collider(
            &derived.standing_collider,
            standing_height,
            cfg.crouch_height,
        );

        derived.hand_collider = Collider::from(cfg.min_ledge_grab_space);
        commands.entity(entity).insert(CharacterControllerDone);
    }
}

fn make_crouching_collider(
    standing_collider: &Collider,
    standing_height: f32,
    requested_height: f32,
) -> Collider {
    let mut crouching_collider = Collider::from(SharedShape(Arc::from(
        standing_collider.shape_scaled().clone_dyn(),
    )));
    let minimum_height = crouching_collider
        .shape_scaled()
        .as_capsule()
        .map_or(f32::EPSILON, |capsule| capsule.radius * 2.0)
        .min(standing_height);
    let requested_height = if requested_height.is_finite() {
        requested_height
    } else {
        standing_height
    };
    let crouching_height = requested_height.clamp(minimum_height, standing_height);

    if let Some(capsule) = crouching_collider.shape_scaled().as_capsule() {
        let radius = capsule.radius;
        crouching_collider = Collider::capsule(radius, crouching_height - radius * 2.0);
    } else {
        let fraction = crouching_height / standing_height;
        crouching_collider.set_scale(vec3(1.0, fraction, 1.0), 16);
    }

    Collider::compound(vec![(
        Vec3::Y * (crouching_height - standing_height) / 2.0,
        Rotation::default(),
        crouching_collider,
    )])
}

#[derive(QueryData)]
#[query_data(mutable, derive(Debug))]
struct Ctx {
    entity: Entity,
    velocity: Write<LinearVelocity>,
    state: Write<CharacterControllerState>,
    derived: Read<CharacterControllerDerivedProps>,
    output: Write<CharacterControllerOutput>,
    transform: Write<Transform>,
    position: Read<Position>,
    rotation: Read<Rotation>,
    input: Write<AccumulatedInput>,
    cfg: Read<CharacterController>,
    water: Read<WaterState>,
    look: Option<Read<CharacterLook>>,
    colliders: Read<RigidBodyColliders>,
    traversal_probe: Has<TraversalProbe>,
}

impl CtxItem<'_, '_> {
    fn collider_global_transform(
        &self,
        physics_transforms: &Query<(&Position, &Rotation)>,
    ) -> Option<Transform> {
        let collider = self.colliders.iter().next()?;

        let (position, rotation) = physics_transforms.get(collider).ok()?;
        let transform = Transform {
            translation: position.0,
            rotation: rotation.0,
            scale: Vec3::ONE,
        };
        Some(transform)
    }
}

#[derive(QueryData)]
#[query_data(mutable, derive(Debug))]
struct ColliderComponents {
    lin_vel: Option<Read<LinearVelocity>>,
    ang_vel: Option<Read<AngularVelocity>>,
    com: Option<Read<ComputedCenterOfMass>>,
    pos: Read<Position>,
    rot: Read<Rotation>,
    friction: Option<Read<Friction>>,
    body: Read<ColliderOf>,
}

#[derive(QueryData)]
#[query_data(mutable, derive(Debug))]
struct RigidBodyComponents {
    body_type: Read<RigidBody>,
    lin_vel: Option<Read<LinearVelocity>>,
    ang_vel: Option<Read<AngularVelocity>>,
    com: Option<Read<ComputedCenterOfMass>>,
    pos: Read<Position>,
    rot: Read<Rotation>,
    friction: Option<Read<Friction>>,
    colliders: Option<Read<RigidBodyColliders>>,
}

#[allow(clippy::too_many_arguments)]
fn run_kcc(
    // Only drive KCCs whose derived colliders have been populated by
    // `setup_collider`. Without this, a just-hydrated character (or a predicted
    // one mid-rollback) still carries the default empty `CharacterControllerDerivedProps`
    // collider, whose AABB is degenerate — avian 0.7 debug-asserts against that
    // and panics the app.
    mut kccs: Query<Ctx, With<CharacterControllerDone>>,
    time: Res<Time>,
    move_and_slide: MoveAndSlide,
    // TODO: allow this to be other KCCs
    colliders: Query<ColliderComponents, (Without<CharacterController>, Without<Sensor>)>,
    rigid_bodies: Query<RigidBodyComponents, Without<CharacterController>>,
    waters: Query<Entity, With<Water>>,
    default_friction: Res<DefaultFriction>,
    physics_transforms: Query<(&Position, &Rotation)>,
) {
    let mut colliders = colliders.transmute_lens_inner();
    let colliders = colliders.query();
    let mut waters = waters.transmute_lens_inner();
    let waters = waters.query();
    for mut ctx in &mut kccs {
        let Some(mut transform) = ctx.collider_global_transform(&physics_transforms) else {
            error!("Cannot update KCC: The collider is in a corrupt state. Skipping.");
            continue;
        };
        // A predicted character can briefly carry a non-finite `Position`/
        // `Rotation` on the first tick after spawn (before replicated state
        // lands) or mid-rollback. That makes `Collider::aabb` degenerate, which
        // avian 0.7's `MoveAndSlide` debug-asserts against (panicking the whole
        // app in debug builds). Skip the character until its pose is finite.
        if !transform.translation.is_finite() || !transform.rotation.is_finite() {
            continue;
        }
        let original_transform = transform;

        ctx.output.crane = None;
        ctx.output.mantle = None;
        ctx.output.traversal_candidate = None;
        ctx.output.touching_entities.clear();
        ctx.state.last_ground.tick(time.delta());
        ctx.state.last_tac.tick(time.delta());
        ctx.state.last_step_up.tick(time.delta());
        ctx.state.step_crossing.tick(time.delta());
        ctx.state.last_step_down.tick(time.delta());
        ctx.state.last_traversal.tick(time.delta());

        depenetrate_character(&move_and_slide, &mut ctx, &mut transform);
        update_grounded(
            &move_and_slide,
            &colliders,
            &rigid_bodies,
            &time,
            &mut ctx,
            &mut transform,
        );

        handle_crouching(&move_and_slide, &waters, &mut ctx, &mut transform);
        cancel_mantle_on_crouch(&mut ctx);

        if ctx.water.level <= WaterLevel::Feet && !is_crossing_step(&time, &ctx) {
            // here we'd handle things like spectator, dead, noclip, etc.
            start_gravity(&time, &mut ctx);
        }

        ctx.state.orientation = ctx
            .look
            .map(CharacterLook::to_quat)
            .unwrap_or(transform.rotation);

        let wish_velocity = calculate_wish_velocity(&ctx);
        let wish_velocity_3d = calculate_3d_wish_velocity(&ctx);
        update_traversal_candidate(
            wish_velocity,
            &time,
            &move_and_slide,
            &colliders,
            &rigid_bodies,
            &mut ctx,
            &mut transform,
        );
        update_crane_state(
            wish_velocity,
            &time,
            &move_and_slide,
            &colliders,
            &rigid_bodies,
            &mut ctx,
            &mut transform,
        );
        update_mantle_state(
            wish_velocity,
            &time,
            &move_and_slide,
            &mut ctx,
            &mut transform,
        );
        if ctx.state.crane.is_some() {
            handle_crane_movement(
                &time,
                &move_and_slide,
                &colliders,
                &rigid_bodies,
                &mut ctx,
                &mut transform,
            );
        } else if ctx.state.mantle.is_some() {
            handle_jump(
                wish_velocity,
                &time,
                &colliders,
                &rigid_bodies,
                &move_and_slide,
                &mut ctx,
                &mut transform,
            );
            handle_mantle_movement(
                &time,
                &move_and_slide,
                &colliders,
                &rigid_bodies,
                &mut ctx,
                &mut transform,
            );
        } else {
            handle_jump(
                wish_velocity,
                &time,
                &colliders,
                &rigid_bodies,
                &move_and_slide,
                &mut ctx,
                &mut transform,
            );

            // Friction is handled before we add in any base velocity. That way, if we are
            // on a conveyor,  we don't slow when standing still, relative to
            // the conveyor.
            friction(
                &time,
                &colliders,
                &rigid_bodies,
                &default_friction,
                &mut ctx,
            );

            validate_velocity(&mut ctx);

            if ctx.water.level > WaterLevel::Feet {
                water_move(
                    wish_velocity_3d,
                    &time,
                    &move_and_slide,
                    &colliders,
                    &mut ctx,
                    &mut transform,
                );
            } else if ctx.state.grounded.is_some() {
                ground_move(
                    wish_velocity,
                    &time,
                    &move_and_slide,
                    &colliders,
                    &mut ctx,
                    &mut transform,
                );
            } else {
                air_move(
                    wish_velocity,
                    &time,
                    &move_and_slide,
                    &colliders,
                    &mut ctx,
                    &mut transform,
                );
            }
        }

        let was_grounded = ctx.state.grounded.is_some();
        update_grounded(
            &move_and_slide,
            &colliders,
            &rigid_bodies,
            &time,
            &mut ctx,
            &mut transform,
        );
        if ctx.state.mantle.is_none() {
            ctx.output.mantle = None;
        }
        if was_grounded {
            handle_climbdown(
                wish_velocity,
                &move_and_slide,
                &time,
                &mut ctx,
                &mut transform,
            );
        }
        validate_velocity(&mut ctx);

        if ctx.water.level <= WaterLevel::Feet && !is_crossing_step(&time, &ctx) {
            finish_gravity(&time, &mut ctx);
        }

        if ctx.state.grounded.is_some() {
            ctx.velocity.y = ctx.state.platform_velocity.y;
            ctx.state.last_ground.reset();
        }
        // TODO: check_falling();

        let movement = original_transform.compute_affine().inverse() * transform.compute_affine();
        *ctx.transform = affine_to_transform(ctx.transform.compute_affine() * movement);
    }
}

fn affine_to_transform(affine: Affine3A) -> Transform {
    let (scale, rotation, translation) = affine.to_scale_rotation_translation();
    Transform {
        translation,
        rotation,
        scale,
    }
}

fn depenetrate_character(
    move_and_slide: &MoveAndSlide,
    ctx: &mut CtxItem,
    transform: &mut Transform,
) {
    let offset = move_and_slide.depenetrate(
        ctx.derived.collider(&ctx.state),
        transform.translation,
        transform.rotation,
        &((&ctx.cfg.move_and_slide).into()),
        &ctx.cfg.filter,
    );
    transform.translation += offset;
}

fn ground_move(
    wish_velocity: Vec3,
    time: &Time,
    move_and_slide: &MoveAndSlide,
    colliders: &Query<ColliderComponents>,
    ctx: &mut CtxItem,
    transform: &mut Transform,
) {
    ctx.velocity.y = 0.0;
    ground_accelerate(wish_velocity, ctx.cfg.acceleration_hz, time, ctx);
    ctx.velocity.y = 0.0;

    ctx.velocity.0 += ctx.state.platform_velocity;
    let speed = ctx.velocity.length();

    if speed < 0.01 {
        // zero velocity out and remove base
        ctx.velocity.0 = -ctx.state.platform_velocity;
        return;
    }

    let mut movement = ctx.velocity.0 * time.delta_secs();
    movement.y = 0.0;

    let Some(blocking_hit) = cast_move(movement, move_and_slide, ctx, transform) else {
        transform.translation += movement;
        ctx.velocity.0 -= ctx.state.platform_velocity;
        depenetrate_character(move_and_slide, ctx, transform);
        snap_to_ground(time, move_and_slide, ctx, transform);
        return;
    };

    step_move(
        time,
        move_and_slide,
        colliders,
        Some(blocking_hit),
        ctx,
        transform,
    );

    ctx.velocity.0 -= ctx.state.platform_velocity;
    snap_to_ground(time, move_and_slide, ctx, transform);
}

fn ground_accelerate(wish_velocity: Vec3, acceleration_hz: f32, time: &Time, ctx: &mut CtxItem) {
    let Ok((wish_dir, wish_speed)) = Dir3::new_and_length(wish_velocity) else {
        return;
    };
    let accel_speed = acceleration_delta(
        wish_speed,
        ctx.velocity.dot(*wish_dir),
        ctx.cfg.speed,
        acceleration_hz,
        time.delta_secs(),
    );
    ctx.velocity.0 += accel_speed * wish_dir;
}

fn acceleration_delta(
    target_speed: f32,
    current_speed: f32,
    standing_speed: f32,
    acceleration_hz: f32,
    delta_secs: f32,
) -> f32 {
    let add_speed = target_speed - current_speed;
    if add_speed <= 0.0 {
        return 0.0;
    }
    (standing_speed * acceleration_hz * delta_secs).min(add_speed)
}

fn air_move(
    wish_velocity: Vec3,
    time: &Time,
    move_and_slide: &MoveAndSlide,
    colliders: &Query<ColliderComponents>,
    ctx: &mut CtxItem,
    transform: &mut Transform,
) {
    air_accelerate(wish_velocity, ctx.cfg.air_acceleration_hz, time, ctx);
    ctx.velocity.0 += ctx.state.platform_velocity;

    step_move(time, move_and_slide, colliders, None, ctx, transform);

    ctx.velocity.0 -= ctx.state.platform_velocity;
}

fn air_accelerate(wish_velocity: Vec3, acceleration_hz: f32, time: &Time, ctx: &mut CtxItem) {
    let Ok((wish_dir, wish_speed)) = Dir3::new_and_length(wish_velocity) else {
        return;
    };
    let accel_speed = acceleration_delta(
        wish_speed.min(ctx.cfg.max_air_wish_speed),
        ctx.velocity.dot(*wish_dir),
        ctx.cfg.speed,
        acceleration_hz,
        time.delta_secs(),
    );
    ctx.velocity.0 += accel_speed * wish_dir;
}

fn water_move(
    mut wish_velocity: Vec3,
    time: &Time,
    move_and_slide: &MoveAndSlide,
    colliders: &Query<ColliderComponents>,
    ctx: &mut CtxItem,
    transform: &mut Transform,
) {
    if ctx.input.swim_up {
        ctx.input.swim_up = false;
        wish_velocity += Vec3::Y * ctx.cfg.speed;
    };
    // Avoid Space + W + Look up to go faster than either alone
    wish_velocity = wish_velocity.clamp_length_max(ctx.cfg.speed);
    if wish_velocity == Vec3::ZERO {
        wish_velocity -= Vec3::Y * ctx.cfg.water_gravity;
    };
    wish_velocity *= ctx.cfg.water_slowdown;

    water_accelerate(wish_velocity, ctx.cfg.water_acceleration_hz, time, ctx);
    ctx.velocity.0 += ctx.state.platform_velocity;

    step_move(time, move_and_slide, colliders, None, ctx, transform);

    ctx.velocity.0 -= ctx.state.platform_velocity;
}

fn water_accelerate(wish_velocity: Vec3, acceleration_hz: f32, time: &Time, ctx: &mut CtxItem) {
    let Ok((wish_dir, wish_speed)) = Dir3::new_and_length(wish_velocity) else {
        return;
    };
    let accel_speed = acceleration_delta(
        wish_speed,
        ctx.velocity.dot(*wish_dir),
        ctx.cfg.speed * ctx.cfg.water_slowdown,
        acceleration_hz,
        time.delta_secs(),
    );
    ctx.velocity.0 += accel_speed * wish_dir;
}

fn step_move(
    time: &Time,
    move_and_slide: &MoveAndSlide,
    colliders: &Query<ColliderComponents>,
    blocking_hit: Option<MoveHitData>,
    ctx: &mut CtxItem,
    transform: &mut Transform,
) {
    let original_position = transform.translation;
    let original_velocity = ctx.velocity.0;
    let original_touching_entities = ctx.output.touching_entities.clone();

    // Slide the direct path
    move_character(time, move_and_slide, ctx, transform);

    let down_touching_entities = ctx.output.touching_entities.clone();
    let down_position = transform.translation;
    let down_velocity = ctx.velocity.0;

    transform.translation = original_position;
    ctx.velocity.0 = original_velocity;
    ctx.output.touching_entities = original_touching_entities;

    // step up
    let cast_dir = Dir3::Y;
    let cast_len = ctx.cfg.step_size;

    let hit = cast_move(cast_dir * cast_len, move_and_slide, ctx, transform);

    let dist = hit.map(|hit| hit.distance).unwrap_or(cast_len);
    transform.translation += cast_dir * dist;

    // Verify we have enough space to stand
    let hit = cast_move(
        ctx.velocity.normalize_or_zero() * ctx.cfg.min_step_ledge_space,
        move_and_slide,
        ctx,
        transform,
    );
    if hit.is_some() {
        transform.translation = down_position;
        ctx.velocity.0 = down_velocity;
        ctx.output.touching_entities = down_touching_entities;
        return;
    }

    // try to slide from upstairs
    move_character(time, move_and_slide, ctx, transform);

    let cast_dir = Dir3::NEG_Y;
    let raised_position = transform.translation;
    let down_cast_len = cast_len + ctx.cfg.ground_distance;
    let local_hit = cast_move(cast_dir * down_cast_len, move_and_slide, ctx, transform);
    let mut landing_height = local_hit
        .filter(|hit| hit.normal1.y >= ctx.cfg.min_walk_cos)
        .map(|hit| raised_position.y - hit.distance);
    let horizontal_velocity = Vec3::new(original_velocity.x, 0.0, original_velocity.z);

    // A capsule can hit the floor or a ledge corner when one tick of movement
    // is short. Probe beyond the blocking contact and solve the support plane
    // height at the candidate's actual horizontal position.
    if let Some(local_hit) = local_hit
        && let Ok(horizontal_direction) = Dir3::new(horizontal_velocity)
    {
        let probe_anchor = blocking_hit.unwrap_or(local_hit).point1;
        let distance_to_contact = (probe_anchor - raised_position)
            .dot(*horizontal_direction)
            .max(0.0);
        let probe_distance = (distance_to_contact + ctx.cfg.min_step_ledge_space).max(0.0);
        let probe_movement = *horizontal_direction * probe_distance;
        if cast_move(probe_movement, move_and_slide, ctx, transform).is_none() {
            transform.translation += probe_movement;
            let support_tolerance = ctx.cfg.move_and_slide.skin_width * 2.0 + 1.0e-4;
            if let Some(probe_hit) =
                cast_move(cast_dir * down_cast_len, move_and_slide, ctx, transform)
                && probe_hit.normal1.y >= ctx.cfg.min_walk_cos
                && blocking_hit.is_none_or(|blocking_hit| {
                    colliders
                        .get(blocking_hit.entity)
                        .ok()
                        .zip(colliders.get(probe_hit.entity).ok())
                        .is_some_and(|(blocking, support)| blocking.body.body == support.body.body)
                })
                && let Some(probe_height) = body_center_height_on_support_plane(
                    ctx.derived.collider(&ctx.state),
                    transform.rotation,
                    raised_position,
                    probe_hit.point1,
                    probe_hit.normal1,
                    ctx.cfg.move_and_slide.skin_width,
                )
                && (probe_height > original_position.y
                    || (ctx.state.step_crossing.elapsed() <= time.delta().mul_f32(2.0)
                        && (probe_height - original_position.y).abs() <= support_tolerance))
                && probe_height <= raised_position.y
                && raised_position.y - probe_height <= local_hit.distance + support_tolerance
            {
                landing_height = Some(probe_height);
            }
        }
    }
    transform.translation = raised_position;

    // If we either fall or slide down, use the direct move-and-slide instead
    let Some(landing_height) = landing_height else {
        transform.translation = down_position;
        ctx.velocity.0 = down_velocity;
        ctx.output.touching_entities = down_touching_entities;
        return;
    };
    transform.translation.y = landing_height;
    depenetrate_character(move_and_slide, ctx, transform);

    let vec_up_pos = transform.translation;

    // use the one that went further
    let down_progress = down_position.xz().distance(original_position.xz());
    let up_progress = raised_position.xz().distance(original_position.xz());
    // The body can remain unsupported until its center passes the ledge edge.
    // Only consecutive validated steps can retain raised-path tie preference.
    let can_continue_step =
        ctx.state.grounded.is_some() || ctx.state.step_crossing.elapsed() <= time.delta();
    let is_step_lift_tie = can_continue_step
        && down_progress <= up_progress + ctx.cfg.move_and_slide.skin_width
        && vec_up_pos.y > down_position.y;
    if down_progress >= up_progress && !is_step_lift_tie {
        transform.translation = down_position;
        ctx.velocity.0 = down_velocity;
        ctx.output.touching_entities = down_touching_entities;
    } else {
        // The rejected direct path can project a step-edge impact into vertical
        // velocity. The accepted raised path clears it during the edge crossing.
        ctx.velocity.y = 0.0;
        ctx.state.last_step_up.reset();
        ctx.state.step_crossing.reset();
    }
}

fn handle_crane_movement(
    time: &Time,
    move_and_slide: &MoveAndSlide,
    colliders: &Query<ColliderComponents>,
    rigid_bodies: &Query<RigidBodyComponents, Without<CharacterController>>,
    ctx: &mut CtxItem,
    transform: &mut Transform,
) {
    let Some(mut crane) = ctx.state.crane.take() else {
        return;
    };

    let Ok(platform) = colliders.get(crane.ledge_entity) else {
        ctx.state.platform_velocity = Vec3::ZERO;
        ctx.state.platform_angular_velocity = Vec3::ZERO;
        return;
    };
    let (ledge_movement, platform_angular_velocity) =
        platform_point_movement(crane.ledge_position, &platform, rigid_bodies, time);
    let (body_movement, _) =
        platform_point_movement(transform.translation, &platform, rigid_bodies, time);
    let platform_rotation = Quat::from_scaled_axis(platform_angular_velocity * time.delta_secs());
    crane.ledge_position += ledge_movement;
    let Ok(wall_normal) = Dir3::new(platform_rotation * *crane.wall_normal) else {
        ctx.state.platform_velocity = Vec3::ZERO;
        ctx.state.platform_angular_velocity = Vec3::ZERO;
        return;
    };
    let Ok(direction) = Dir3::new(Vec3::new(-wall_normal.x, 0.0, -wall_normal.z)) else {
        ctx.state.platform_velocity = Vec3::ZERO;
        ctx.state.platform_angular_velocity = Vec3::ZERO;
        return;
    };
    crane.wall_normal = wall_normal;
    crane.direction = direction;
    let platform_velocity = body_movement / time.delta_secs();
    ctx.state.platform_velocity = platform_velocity;
    ctx.state.platform_angular_velocity = platform_angular_velocity;

    if !crane.contact_time_left.is_zero() {
        if !has_crane_wall(crane.direction, move_and_slide, ctx, transform) {
            ctx.state.platform_velocity = Vec3::ZERO;
            ctx.state.platform_angular_velocity = Vec3::ZERO;
            return;
        }
        ctx.output.crane = Some(CraneOutput {
            support: crane.support,
            phase: CranePhase::LedgeContact,
            ledge_position: crane.ledge_position,
            wall_normal: crane.wall_normal,
        });
        ctx.velocity.0 = platform_velocity;
        move_character(time, move_and_slide, ctx, transform);
        ctx.velocity.0 -= platform_velocity;
        crane.contact_time_left = crane.contact_time_left.saturating_sub(time.delta());
        ctx.state.crane = Some(crane);
        return;
    }

    let wall_before_move = has_crane_wall(crane.direction, move_and_slide, ctx, transform);
    if crane.height_left > f32::EPSILON && !wall_before_move {
        ctx.state.platform_velocity = Vec3::ZERO;
        ctx.state.platform_angular_velocity = Vec3::ZERO;
        return;
    }
    let mut blocked_above = false;
    if crane.height_left > 0.0 && wall_before_move {
        let cast_len = (ctx.cfg.crane_speed * time.delta_secs()).min(crane.height_left);
        let top_hit = cast_move(Vec3::Y * cast_len, move_and_slide, ctx, transform);
        let travel_dist = top_hit.map(|hit| hit.distance).unwrap_or(cast_len);
        transform.translation.y += travel_dist;
        crane.height_left = (crane.height_left - travel_dist).max(0.0);
        blocked_above = top_hit.is_some() && crane.height_left > f32::EPSILON;
        if travel_dist > 0.0 {
            ctx.state.last_step_up.reset();
        }
    }

    let moving_onto_ledge = crane.height_left <= f32::EPSILON;
    ctx.output.crane = Some(CraneOutput {
        support: crane.support,
        phase: if moving_onto_ledge {
            CranePhase::LedgeEntry
        } else {
            CranePhase::VerticalTravel
        },
        ledge_position: crane.ledge_position,
        wall_normal: crane.wall_normal,
    });
    let relative_velocity = if moving_onto_ledge {
        let move_speed = if time.delta_secs() > 0.0 {
            ctx.cfg
                .speed
                .min(crane.move_distance_left / time.delta_secs())
        } else {
            0.0
        };
        *crane.direction * move_speed
    } else {
        Vec3::ZERO
    };
    let position_before_move = transform.translation;
    ctx.velocity.0 = relative_velocity + platform_velocity;
    move_character(time, move_and_slide, ctx, transform);
    ctx.velocity.0 -= platform_velocity;

    if blocked_above && !moving_onto_ledge {
        ctx.velocity.0 = Vec3::ZERO;
        return;
    }
    if !moving_onto_ledge {
        ctx.state.crane = Some(crane);
        return;
    }

    let actual_relative_movement = transform.translation - position_before_move - body_movement;
    let progress = actual_relative_movement.dot(*crane.direction).max(0.0);
    if progress <= 1.0e-5 {
        ctx.velocity.0 = Vec3::ZERO;
        return;
    }
    crane.move_distance_left = (crane.move_distance_left - progress).max(0.0);
    if crane.move_distance_left > f32::EPSILON {
        ctx.state.crane = Some(crane);
    }
}

fn has_crane_wall(
    direction: Dir3,
    move_and_slide: &MoveAndSlide,
    ctx: &CtxItem,
    transform: &mut Transform,
) -> bool {
    let Some(wall_hit) = cast_move(
        direction * ctx.cfg.min_crane_ledge_space,
        move_and_slide,
        ctx,
        transform,
    ) else {
        return false;
    };
    let Ok(wall_normal) = Dir3::new(vec3(wall_hit.normal1.x, 0.0, wall_hit.normal1.z)) else {
        return false;
    };
    (-wall_normal).dot(*direction) >= ctx.cfg.min_crane_cos
}

fn handle_mantle_movement(
    time: &Time,
    move_and_slide: &MoveAndSlide,
    colliders: &Query<ColliderComponents>,
    rigid_bodies: &Query<RigidBodyComponents, Without<CharacterController>>,
    ctx: &mut CtxItem,
    transform: &mut Transform,
) {
    let Some(mut mantle_state) = ctx.state.mantle.take() else {
        return;
    };

    ctx.velocity.0 = Vec3::ZERO;

    let Some((wall_entity, _wall_point, wall_normal)) = closest_wall_normal(
        ctx.cfg.max_ledge_grab_distance,
        move_and_slide,
        ctx,
        transform,
    ) else {
        // Stop mantling if there is no wall close enough to us.
        return;
    };
    let Some(wall_hit) = cast_move(
        -wall_normal * ctx.cfg.max_ledge_grab_distance,
        move_and_slide,
        ctx,
        transform,
    ) else {
        // Stop mantling if the nearest wall isn't within the max grab distance.
        return;
    };

    let Ok(platform) = colliders.get(mantle_state.ledge_entity) else {
        return;
    };
    let ledge_body = platform.body.body;
    if [wall_entity, wall_hit.entity]
        .into_iter()
        .any(|entity| !is_compatible_mantle_surface(ledge_body, entity, colliders, rigid_bodies))
    {
        return;
    }
    let follow_tolerance = mantle_follow_tolerance(ctx.cfg);
    let was_attached = is_mantle_attached(transform.translation, &mantle_state, follow_tolerance);
    let mut attachment_filter = ctx.cfg.filter.clone();
    if let Ok(ledge_rigid_body) = rigid_bodies.get(ledge_body)
        && let Some(ledge_colliders) = ledge_rigid_body.colliders
    {
        attachment_filter.excluded_entities.extend(ledge_colliders);
    }
    attachment_filter.excluded_entities.extend([
        mantle_state.ledge_entity,
        wall_entity,
        wall_hit.entity,
    ]);
    mantle_state.wall_normal = wall_normal;
    let (ledge_movement, platform_angular_velocity) =
        platform_point_movement(mantle_state.ledge_position, &platform, rigid_bodies, time);
    let platform_rotation = Quat::from_scaled_axis(platform_angular_velocity * time.delta_secs());
    let (mut required_attachment_movement, mut ledge_attachment_movement) =
        advance_mantle_attachment(
            transform.translation,
            &mut mantle_state.ledge_position,
            &mut mantle_state.body_offset_from_ledge,
            ledge_movement,
            platform_rotation,
        );
    mantle_state.wall_normal = Dir3::new(platform_rotation * *mantle_state.wall_normal)
        .unwrap_or(mantle_state.wall_normal);
    let Some(wall_support_distance) = collider_support_distance(
        ctx.derived.collider(&ctx.state),
        transform.rotation,
        -mantle_state.wall_normal,
    ) else {
        return;
    };
    let wall_distance = wall_support_distance + ctx.cfg.move_and_slide.skin_width;
    let clearance_correction = *mantle_state.wall_normal
        * (wall_distance
            - mantle_state
                .body_offset_from_ledge
                .dot(*mantle_state.wall_normal));
    mantle_state.body_offset_from_ledge += clearance_correction;
    required_attachment_movement += clearance_correction;
    ledge_attachment_movement += clearance_correction;
    let attachment_velocity = ledge_attachment_movement / time.delta_secs();
    if mantle_state.attachment_velocity.is_some_and(|previous| {
        exceeds_mantle_acceleration(
            previous,
            attachment_velocity,
            time.delta_secs(),
            ctx.cfg.max_mantle_acceleration,
        )
    }) {
        ctx.state.platform_velocity = Vec3::ZERO;
        return;
    }
    mantle_state.attachment_velocity = Some(attachment_velocity);
    ctx.state.platform_velocity = attachment_velocity;
    ctx.state.platform_angular_velocity = platform_angular_velocity;
    ctx.output.mantle = Some(MantleOutput {
        wall_normal: mantle_state.wall_normal,
        ledge_position: mantle_state.ledge_position,
        ledge_entity: mantle_state.ledge_entity,
    });

    let position_before_move = transform.translation;
    let requested_movement = mantle_requested_movement(
        required_attachment_movement,
        ledge_attachment_movement,
        was_attached,
        ctx.cfg.mantle_speed,
        time.delta_secs(),
    );
    let requested_velocity = requested_movement / time.delta_secs();

    ctx.velocity.0 = requested_velocity;
    move_character_with_filter(time, move_and_slide, &attachment_filter, ctx, transform);
    ctx.velocity.0 -= requested_velocity;

    let actual_movement = transform.translation - position_before_move;
    mantle_state.attachment_follow_error =
        attachment_follow_error(actual_movement, requested_movement);
    if mantle_state.attachment_follow_error > follow_tolerance {
        ctx.velocity.0 = Vec3::ZERO;
        ctx.state.platform_velocity = Vec3::ZERO;
        return;
    }

    ctx.state.mantle = Some(mantle_state);
}

fn is_compatible_mantle_surface(
    ledge_body: Entity,
    surface_entity: Entity,
    colliders: &Query<ColliderComponents>,
    rigid_bodies: &Query<RigidBodyComponents, Without<CharacterController>>,
) -> bool {
    let Ok(surface) = colliders.get(surface_entity) else {
        return false;
    };
    let surface_body = surface.body.body;
    if surface_body == ledge_body {
        return true;
    }
    let (Ok(ledge), Ok(surface)) = (rigid_bodies.get(ledge_body), rigid_bodies.get(surface_body))
    else {
        return false;
    };
    mantle_surface_bodies_are_compatible(
        ledge_body,
        surface_body,
        *ledge.body_type,
        *surface.body_type,
    )
}

fn mantle_surface_bodies_are_compatible(
    ledge_body: Entity,
    surface_body: Entity,
    ledge_body_type: RigidBody,
    surface_body_type: RigidBody,
) -> bool {
    ledge_body == surface_body
        || matches!(
            (ledge_body_type, surface_body_type),
            (RigidBody::Static, RigidBody::Static)
        )
}

fn exceeds_mantle_acceleration(
    previous_velocity: Vec3,
    current_velocity: Vec3,
    delta_secs: f32,
    maximum: f32,
) -> bool {
    if !previous_velocity.is_finite()
        || !current_velocity.is_finite()
        || !delta_secs.is_finite()
        || delta_secs <= 0.0
        || !maximum.is_finite()
        || maximum < 0.0
    {
        return true;
    }
    ((current_velocity - previous_velocity) / delta_secs).length() > maximum
}

fn advance_mantle_attachment(
    body_position: Vec3,
    ledge_position: &mut Vec3,
    body_offset_from_ledge: &mut Vec3,
    ledge_movement: Vec3,
    platform_rotation: Quat,
) -> (Vec3, Vec3) {
    let previous_body_target = *ledge_position + *body_offset_from_ledge;
    *ledge_position += ledge_movement;
    *body_offset_from_ledge = platform_rotation * *body_offset_from_ledge;
    let body_target = *ledge_position + *body_offset_from_ledge;
    (
        body_target - body_position,
        body_target - previous_body_target,
    )
}

fn mantle_follow_tolerance(controller: &CharacterController) -> f32 {
    controller.move_and_slide.skin_width * 2.0 + 1.0e-4
}

fn is_mantle_attached(body_position: Vec3, mantle: &MantleState, follow_tolerance: f32) -> bool {
    let attachment_error = mantle.ledge_position + mantle.body_offset_from_ledge - body_position;
    attachment_error.is_finite() && attachment_error.length() <= follow_tolerance
}

fn mantle_requested_movement(
    required_movement: Vec3,
    attachment_target_movement: Vec3,
    is_attached: bool,
    mantle_speed: f32,
    delta_secs: f32,
) -> Vec3 {
    if is_attached {
        return required_movement;
    }
    let maximum_relative_movement = if mantle_speed.is_finite() && delta_secs.is_finite() {
        (mantle_speed * delta_secs).max(0.0)
    } else {
        0.0
    };
    attachment_target_movement
        + (required_movement - attachment_target_movement)
            .clamp_length_max(maximum_relative_movement)
}

fn attachment_follow_error(actual_movement: Vec3, requested_movement: Vec3) -> f32 {
    if !actual_movement.is_finite() || !requested_movement.is_finite() {
        return f32::INFINITY;
    }
    (requested_movement - actual_movement).length()
}

fn update_crane_state(
    wish_velocity: Vec3,
    time: &Time,
    move_and_slide: &MoveAndSlide,
    colliders: &Query<ColliderComponents>,
    rigid_bodies: &Query<RigidBodyComponents, Without<CharacterController>>,
    ctx: &mut CtxItem,
    transform: &mut Transform,
) {
    if ctx.state.crane.is_some()
        || ctx.state.mantle.as_ref().is_some_and(|mantle| {
            !is_mantle_attached(
                transform.translation,
                mantle,
                mantle_follow_tolerance(ctx.cfg),
            )
        })
    {
        return;
    }
    let Some(crane_time) = ctx.input.craned.clone() else {
        return;
    };
    if crane_time.elapsed() > ctx.cfg.crane_input_buffer
        || !can_start_traversal(ctx.cfg, &ctx.state)
    {
        return;
    }

    let mantle_wish_velocity = ctx
        .state
        .mantle
        .as_ref()
        .and_then(|mantle| mantle_crane_wish_velocity(mantle.wall_normal, ctx.cfg.speed));
    let crane_wish_velocity = mantle_wish_velocity.unwrap_or_else(|| {
        traversal_wish_velocity(wish_velocity, ctx.state.orientation, ctx.cfg.speed)
    });
    let reach = crane_reach_for_state(&ctx.state);
    let Some(ledge) = available_crane_height(
        crane_wish_velocity,
        reach,
        time,
        move_and_slide,
        TraversalSurfaces {
            colliders,
            rigid_bodies,
        },
        ctx,
        transform,
    ) else {
        return;
    };

    ctx.input.craned = None;
    // Ensure we don't immediately jump on the surface if crane and jump are bound
    // to the same key
    ctx.input.jumped = None;
    ctx.input.mantled = None;
    ctx.input.tac = None;

    ctx.state.mantle = None;
    ctx.state.crane = Some(CraneState {
        contact_time_left: ctx.cfg.crane_contact_duration,
        height_left: ledge.height,
        move_distance_left: ledge.move_distance,
        direction: -ledge.wall_normal,
        support: crane_support(
            ledge.position,
            transform.translation,
            ctx.cfg.crane_waist_height,
        ),
        ledge_position: ledge.position,
        ledge_entity: ledge.entity,
        wall_normal: ledge.wall_normal,
    });
    ctx.state.last_traversal.reset();
    ctx.output.traversal_candidate = None;
}

fn crane_support(
    ledge_position: Vec3,
    body_position: Vec3,
    crane_waist_height: f32,
) -> CraneSupport {
    if ledge_position.y > body_position.y + crane_waist_height {
        CraneSupport::Hands
    } else {
        CraneSupport::Foot
    }
}

fn mantle_crane_wish_velocity(wall_normal: Dir3, speed: f32) -> Option<Vec3> {
    let toward_wall = Vec3::new(-wall_normal.x, 0.0, -wall_normal.z).try_normalize()?;
    Some(toward_wall * speed)
}

fn traversal_wish_velocity(wish_velocity: Vec3, orientation: Quat, speed: f32) -> Vec3 {
    if wish_velocity.length_squared() > f32::EPSILON {
        return wish_velocity;
    }
    let facing = forward(orientation);
    Vec3::new(facing.x, 0.0, facing.z).normalize_or_zero() * speed
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct AvailableLedge {
    height: f32,
    move_distance: f32,
    position: Vec3,
    entity: Entity,
    wall_normal: Dir3,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct LedgeCastConfig {
    min_depth: f32,
    min_cos: f32,
    max_height: f32,
}

#[derive(Clone, Copy)]
struct TraversalSurfaces<'a, 'w, 's> {
    colliders: &'a Query<'w, 's, ColliderComponents>,
    rigid_bodies: &'a Query<'w, 's, RigidBodyComponents, Without<CharacterController>>,
}

fn available_crane_height(
    wish_velocity: Vec3,
    reach: CraneReach,
    time: &Time,
    move_and_slide: &MoveAndSlide,
    surfaces: TraversalSurfaces,
    ctx: &mut CtxItem,
    transform: &mut Transform,
) -> Option<AvailableLedge> {
    available_ledge_height(
        wish_velocity,
        LedgeCastConfig {
            min_depth: ctx.cfg.min_crane_ledge_space,
            min_cos: ctx.cfg.min_crane_cos,
            max_height: crane_height(
                ctx.cfg,
                reach,
                &ctx.state,
                ctx.derived
                    .standing_body_height(ctx.cfg.move_and_slide.skin_width),
            ),
        },
        time,
        move_and_slide,
        surfaces,
        ctx,
        transform,
    )
}

fn available_ledge_height(
    wish_velocity: Vec3,
    cast: LedgeCastConfig,
    time: &Time,
    move_and_slide: &MoveAndSlide,
    surfaces: TraversalSurfaces,
    ctx: &mut CtxItem,
    transform: &mut Transform,
) -> Option<AvailableLedge> {
    let original_position = transform.translation;
    let original_velocity = ctx.velocity.0;

    let wish_dir = if let Ok(wish_dir) = Dir3::new(wish_velocity) {
        wish_dir
    } else if let Ok(vel_dir) = Dir3::new(vec3(ctx.velocity.0.x, 0.0, ctx.velocity.0.z)) {
        vel_dir
    } else {
        ctx.velocity.0 = original_velocity;
        return None;
    };

    ctx.velocity.y = 0.0;
    ground_accelerate(wish_velocity, ctx.cfg.acceleration_hz, time, ctx);
    ctx.velocity.y = 0.0;
    ctx.velocity.0 += ctx.state.platform_velocity;

    // Check wall
    let cast_dir = wish_dir;
    let cast_len = cast.min_depth;
    let Some(wall_hit) = cast_move(cast_dir * cast_len, move_and_slide, ctx, transform) else {
        // nothing to move onto
        ctx.velocity.0 = original_velocity;
        return None;
    };
    if wall_hit.normal1.y.abs() >= ctx.cfg.min_walk_cos {
        ctx.velocity.0 = original_velocity;
        return None;
    }
    let Ok(wall_normal) = Dir3::new(vec3(wall_hit.normal1.x, 0.0, wall_hit.normal1.z)) else {
        ctx.velocity.0 = original_velocity;
        return None;
    };

    let move_direction = -wall_normal;
    let alignment = move_direction.dot(*wish_dir);
    if alignment < cast.min_cos {
        ctx.velocity.0 = original_velocity;
        return None;
    }
    let Some(support_distance) = collider_support_distance(
        ctx.derived.collider(&ctx.state),
        transform.rotation,
        move_direction,
    ) else {
        ctx.velocity.0 = original_velocity;
        return None;
    };
    let move_distance = wall_hit.distance * alignment
        + support_distance
        + ctx.cfg.move_and_slide.skin_width
        + cast.min_depth;

    // step up
    let cast_dir = Dir3::Y;
    let cast_len = cast.max_height;

    let hit = cast_move(cast_dir * cast_len, move_and_slide, ctx, transform);

    let up_dist = hit.map(|hit| hit.distance).unwrap_or(cast_len);
    transform.translation += cast_dir * up_dist;

    // Move onto ledge (penetration explicitly allowed since the ledge can be below
    // a wall)
    transform.translation += move_direction * move_distance;

    // Move down
    let cast_dir = Dir3::NEG_Y;
    let cast_len = up_dist;
    let Some(down_dist) =
        cast_move(cast_dir * cast_len, move_and_slide, ctx, transform).map(|hit| hit.distance)
    else {
        transform.translation = original_position;
        ctx.velocity.0 = original_velocity;
        return None;
    };
    let ledge_height = up_dist - down_dist;

    // Okay, we found a potentially ledge!
    transform.translation = original_position;

    // step up
    transform.translation.y += ledge_height;

    // check the full climb

    // make sure we have enough space to land
    let cast_dir = move_direction;
    let cast_len = move_distance;
    if cast_move(cast_dir * cast_len, move_and_slide, ctx, transform).is_some() {
        transform.translation = original_position;
        ctx.velocity.0 = original_velocity;
        return None;
    };
    transform.translation += cast_dir * cast_len;

    let cast_dir = Dir3::NEG_Y;
    let cast_len = ledge_height;
    let hit = cast_move(cast_dir * cast_len, move_and_slide, ctx, transform);

    // Reset KCC from speculative climb to actual current state
    transform.translation = original_position;
    ctx.velocity.0 = original_velocity;

    // If this doesn't hit, our climb was actually going through geometry. Bail.
    let hit = hit?;
    if hit.normal1.y < ctx.cfg.min_walk_cos {
        return None;
    }
    let ledge_body = surfaces.colliders.get(hit.entity).ok()?.body.body;
    if !is_compatible_mantle_surface(
        ledge_body,
        wall_hit.entity,
        surfaces.colliders,
        surfaces.rigid_bodies,
    ) {
        return None;
    }
    let ledge_position = mantle_ledge_position(wall_hit.point1, wall_normal, hit.point1)?;

    Some(AvailableLedge {
        height: ledge_height,
        move_distance,
        position: ledge_position,
        entity: hit.entity,
        wall_normal,
    })
}

fn update_traversal_candidate(
    wish_velocity: Vec3,
    time: &Time,
    move_and_slide: &MoveAndSlide,
    colliders: &Query<ColliderComponents>,
    rigid_bodies: &Query<RigidBodyComponents, Without<CharacterController>>,
    ctx: &mut CtxItem,
    transform: &mut Transform,
) {
    if !ctx.traversal_probe
        || ctx.input.crouched
        || !can_start_traversal(ctx.cfg, &ctx.state)
        || ctx.state.crane.is_some()
        || ctx.state.mantle.is_some()
    {
        return;
    }

    let probe_wish_velocity =
        traversal_wish_velocity(wish_velocity, ctx.state.orientation, ctx.cfg.speed);
    let crane_reach = crane_reach_for_state(&ctx.state);
    if let Some(ledge) = available_crane_height(
        probe_wish_velocity,
        crane_reach,
        time,
        move_and_slide,
        TraversalSurfaces {
            colliders,
            rigid_bodies,
        },
        ctx,
        transform,
    ) {
        ctx.output.traversal_candidate = Some(TraversalCandidate {
            kind: TraversalKind::Crane,
            ledge_position: ledge.position,
            wall_normal: ledge.wall_normal,
        });
        return;
    }

    if let Some((_, mantle)) =
        available_mantle_height(probe_wish_velocity, time, move_and_slide, ctx, transform)
    {
        ctx.output.traversal_candidate = Some(TraversalCandidate {
            kind: TraversalKind::Mantle,
            ledge_position: mantle.ledge_position,
            wall_normal: mantle.wall_normal,
        });
    }
}

fn update_mantle_state(
    wish_velocity: Vec3,
    time: &Time,
    move_and_slide: &MoveAndSlide,
    ctx: &mut CtxItem,
    transform: &mut Transform,
) {
    if ctx.state.crane.is_some() {
        ctx.state.mantle = None;
        return;
    }
    if ctx.state.mantle.is_some() {
        return;
    }

    let Some(mantle_time) = ctx.input.mantled.clone() else {
        return;
    };
    if mantle_time.elapsed() > ctx.cfg.mantle_input_buffer
        || !can_start_traversal(ctx.cfg, &ctx.state)
    {
        return;
    }

    let Some((mantle_state, mantle_output)) =
        available_mantle_height(wish_velocity, time, move_and_slide, ctx, transform)
    else {
        return;
    };

    ctx.input.craned = None;
    ctx.input.mantled = None;
    // Ensure we don't immediately jump on the surface if mantle and jump are bound
    // to the same key
    ctx.input.jumped = None;

    ctx.state.mantle = Some(mantle_state);
    ctx.state.last_traversal.reset();
    ctx.output.mantle = Some(mantle_output);
    ctx.output.traversal_candidate = None;
}

fn available_mantle_height(
    wish_velocity: Vec3,
    time: &Time,
    move_and_slide: &MoveAndSlide,
    ctx: &mut CtxItem,
    transform: &mut Transform,
) -> Option<(MantleState, MantleOutput)> {
    let original_position = transform.translation;
    let original_velocity = ctx.velocity.0;

    let wish_dir = if let Ok(wish_dir) = Dir3::new(wish_velocity) {
        wish_dir
    } else if let Ok(fwd) = Dir3::new({
        let fwd = forward(ctx.state.orientation);
        vec3(fwd.x, 0.0, fwd.z)
    }) {
        fwd
    } else {
        return None;
    };

    ctx.velocity.y = 0.0;
    ground_accelerate(wish_velocity, ctx.cfg.acceleration_hz, time, ctx);
    ctx.velocity.y = 0.0;
    ctx.velocity.0 += ctx.state.platform_velocity;

    // Check wall
    let cast_dir = wish_dir;
    let cast_len = ctx.cfg.max_ledge_grab_distance;
    let Some(wall_hit) = cast_move(cast_dir * cast_len, move_and_slide, ctx, transform) else {
        // nothing to move onto
        ctx.velocity.0 = original_velocity;
        return None;
    };
    let wall_normal = Dir3::new_unchecked(wall_hit.normal1);

    if !is_facing_mantle(
        transform.rotation,
        wall_normal,
        ctx.cfg.min_mantle_facing_cos,
    ) {
        ctx.velocity.0 = original_velocity;
        return None;
    }

    if (-wall_normal).dot(*wish_dir) < ctx.cfg.min_mantle_cos {
        ctx.velocity.0 = original_velocity;
        return None;
    }

    transform.translation += cast_dir * wall_hit.distance;
    depenetrate_character(move_and_slide, ctx, transform);
    let wall_pos = transform.translation;

    // step up
    let cast_dir = Dir3::Y;
    let cast_len = mantle_cast_height(ctx.cfg, ctx.state.grounded.is_some());

    let up_dist = cast_move_hands(cast_dir * cast_len, move_and_slide, ctx, transform)
        .map(|hit| hit.distance)
        .unwrap_or(cast_len);
    transform.translation += cast_dir * up_dist;

    let Some(body_support_distance) = collider_support_distance(
        ctx.derived.collider(&ctx.state),
        transform.rotation,
        -wall_normal,
    ) else {
        transform.translation = original_position;
        ctx.velocity.0 = original_velocity;
        return None;
    };
    let body_to_wall_dist = body_support_distance + ctx.cfg.move_and_slide.skin_width;
    let ledge_probe_depth =
        ctx.cfg.min_mantle_ledge_space + ctx.cfg.min_ledge_grab_space.half_size.z;
    let hand_to_wall_dist = body_to_wall_dist + ledge_probe_depth;
    // Move onto ledge (penetration explicitly allowed since the ledge can be below
    // a wall)
    transform.translation += -wall_normal * hand_to_wall_dist;

    // Move down
    let cast_dir = Dir3::NEG_Y;
    let cast_len = up_dist;
    let Some(down_dist) = cast_move_hands(cast_dir * cast_len, move_and_slide, ctx, transform)
        .map(|hit| hit.distance)
    else {
        transform.translation = original_position;
        ctx.velocity.0 = original_velocity;
        return None;
    };

    let ledge_height = up_dist - down_dist;

    // Okay, we found a potential mantle!
    transform.translation = wall_pos;

    // step up
    transform.translation.y += ledge_height;

    // check the full mantle

    // make sure we have enough space to land
    let cast_dir = -wall_normal;
    let cast_len = hand_to_wall_dist;
    if cast_move_hands(cast_dir * cast_len, move_and_slide, ctx, transform).is_some() {
        transform.translation = original_position;
        ctx.velocity.0 = original_velocity;
        return None;
    };
    transform.translation += cast_dir * cast_len;

    let cast_dir = Dir3::NEG_Y;
    let cast_len = ledge_height;
    let hit = cast_move_hands(cast_dir * cast_len, move_and_slide, ctx, transform);

    // Reset KCC from speculative mantle to actual current state
    transform.translation = original_position;
    ctx.velocity.0 = original_velocity;

    if !is_above_crane_reach(
        ledge_height,
        ctx.cfg,
        ctx.derived
            .standing_body_height(ctx.cfg.move_and_slide.skin_width),
        ctx.state.grounded.is_some(),
    ) {
        return None;
    }

    // If this doesn't hit, our mantle was actually going through geometry. Bail.
    let hit = hit?;
    if hit.normal1.y < ctx.cfg.min_walk_cos {
        return None;
    }

    let ledge_position = mantle_ledge_position(wall_hit.point1, wall_normal, hit.point1)?;
    let body_offset_from_ledge =
        mantle_body_offset(wall_normal, body_to_wall_dist, ctx.cfg.mantle_body_offset_y)?;

    Some((
        MantleState {
            ledge_position,
            body_offset_from_ledge,
            ledge_entity: hit.entity,
            wall_normal,
            look_yaw_offset: 0.0,
            attachment_velocity: None,
            attachment_follow_error: 0.0,
        },
        MantleOutput {
            wall_normal,
            ledge_position,
            ledge_entity: hit.entity,
        },
    ))
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum CraneReach {
    Full,
    ArmBase,
    Mantle,
}

fn crane_reach_for_state(state: &CharacterControllerState) -> CraneReach {
    if state.mantle.is_some() {
        CraneReach::Mantle
    } else if state.grounded.is_some() {
        CraneReach::Full
    } else {
        CraneReach::ArmBase
    }
}

fn crane_height(
    controller: &CharacterController,
    reach: CraneReach,
    state: &CharacterControllerState,
    standing_body_height: f32,
) -> f32 {
    match reach {
        CraneReach::Full => controller.grounded_crane_height,
        CraneReach::ArmBase => controller.airborne_crane_height,
        CraneReach::Mantle => {
            state
                .mantle
                .as_ref()
                .map_or(controller.grounded_crane_height, |mantle| {
                    standing_body_height - mantle.body_offset_from_ledge.y
                        + controller.ground_distance
                })
        }
    }
}

fn crane_reach_in_mantle_frame(
    controller: &CharacterController,
    standing_body_height: f32,
    is_grounded: bool,
) -> f32 {
    let crane_height = if is_grounded {
        controller.grounded_crane_height
    } else {
        controller.airborne_crane_height
    };
    crane_height - standing_body_height
        + controller.min_ledge_grab_space.half_size.y
        + controller.move_and_slide.skin_width
}

fn is_above_crane_reach(
    ledge_height: f32,
    controller: &CharacterController,
    standing_body_height: f32,
    is_grounded: bool,
) -> bool {
    ledge_height > crane_reach_in_mantle_frame(controller, standing_body_height, is_grounded)
}

fn mantle_cast_height(controller: &CharacterController, is_grounded: bool) -> f32 {
    controller.mantle_height
        + if is_grounded {
            controller.jump_height
        } else {
            0.0
        }
}

fn mantle_ledge_position(
    wall_position: Vec3,
    wall_normal: Dir3,
    top_position: Vec3,
) -> Option<Vec3> {
    let ledge_position =
        top_position - *wall_normal * (top_position - wall_position).dot(*wall_normal);
    ledge_position.is_finite().then_some(ledge_position)
}

fn body_center_height_on_support_plane(
    collider: &Collider,
    rotation: Quat,
    body_position: Vec3,
    support_point: Vec3,
    support_normal: Vec3,
    skin_width: f32,
) -> Option<f32> {
    let normal = Dir3::new(support_normal).ok()?;
    if normal.y <= f32::EPSILON {
        return None;
    }
    let toward_support = Dir3::new(-*normal).ok()?;
    let support_distance = collider_support_distance(collider, rotation, toward_support)?;
    let horizontal_offset = body_position - support_point;
    let height = support_point.y
        + (support_distance + skin_width
            - horizontal_offset.x * normal.x
            - horizontal_offset.z * normal.z)
            / normal.y;
    height.is_finite().then_some(height)
}

fn collider_support_distance(collider: &Collider, rotation: Quat, direction: Dir3) -> Option<f32> {
    let local_direction = rotation.inverse() * *direction;
    let shape = collider.shape_scaled();
    let distance = if let Some(compound) = shape.as_compound() {
        compound.shapes().iter().try_fold(
            f32::NEG_INFINITY,
            |maximum, (child_transform, child_shape)| {
                let support = child_shape.as_support_map()?;
                let point = support.support_point(child_transform, local_direction);
                Some(maximum.max(point.dot(local_direction)))
            },
        )?
    } else {
        let support = shape.as_support_map()?;
        support
            .local_support_point(local_direction)
            .dot(local_direction)
    };
    distance.is_finite().then_some(distance)
}

fn mantle_body_offset(wall_normal: Dir3, wall_distance: f32, vertical_offset: f32) -> Option<Vec3> {
    let wall_normal = Vec3::new(wall_normal.x, 0.0, wall_normal.z).try_normalize()?;
    let mut offset = wall_normal * wall_distance;
    offset.y = vertical_offset;
    offset.is_finite().then_some(offset)
}

fn handle_climbdown(
    wish_velocity: Vec3,
    move_and_slide: &MoveAndSlide,
    time: &Time,
    ctx: &mut CtxItem,
    transform: &mut Transform,
) {
    if ctx.state.grounded.is_some() {
        return;
    }
    let Some(last_movement) = ctx.input.last_movement else {
        return;
    };
    if last_movement.y >= 0.0 {
        return;
    }
    let Some(climbdown_time) = ctx.input.climbdown.clone() else {
        return;
    };
    if climbdown_time.elapsed() > ctx.cfg.climbdown_input_buffer
        || !can_start_traversal(ctx.cfg, &ctx.state)
    {
        return;
    }
    // step down
    let cast_dir = Dir3::NEG_Y;
    let cast_len = ctx.cfg.grounded_crane_height;
    if cast_move(cast_dir * cast_len, move_and_slide, ctx, transform).is_some() {
        return;
    };
    let original_position = transform.translation;
    transform.translation += cast_dir * cast_len;

    let Some((mantle_state, mantle_output)) =
        available_mantle_height(-wish_velocity, time, move_and_slide, ctx, transform)
    else {
        transform.translation = original_position;
        return;
    };

    ctx.input.craned = None;
    ctx.input.mantled = None;
    ctx.input.jumped = None;
    ctx.input.climbdown = None;

    ctx.state.mantle = Some(mantle_state);
    ctx.state.last_traversal.reset();
    ctx.output.mantle = Some(mantle_output);
    ctx.output.traversal_candidate = None;
}

fn can_start_traversal(controller: &CharacterController, state: &CharacterControllerState) -> bool {
    state.last_traversal.elapsed() >= controller.traversal_cooldown
}

fn move_character(
    time: &Time,
    move_and_slide: &MoveAndSlide,
    ctx: &mut CtxItem,
    transform: &mut Transform,
) {
    let filter = ctx.cfg.filter.clone();
    move_character_with_filter(time, move_and_slide, &filter, ctx, transform);
}

fn move_character_with_filter(
    time: &Time,
    move_and_slide: &MoveAndSlide,
    filter: &SpatialQueryFilter,
    ctx: &mut CtxItem,
    transform: &mut Transform,
) {
    let mut config = ctx.cfg.move_and_slide.clone();
    if let Some(grounded) = ctx.state.grounded {
        config.planes.push(Dir3::new_unchecked(grounded.normal1));
    }

    let out = move_and_slide.move_and_slide(
        ctx.derived.collider(&ctx.state),
        transform.translation,
        transform.rotation,
        ctx.velocity.0,
        time.delta(),
        &config,
        filter,
        |hit| {
            ctx.output.touching_entities.push(hit.into());
            MoveAndSlideHitResponse::Accept
        },
    );
    let lost_velocity = (ctx.velocity.0 - out.projected_velocity).length();
    ctx.state.tac_velocity = ctx.state.tac_velocity * 0.99 + lost_velocity;
    transform.translation = out.position;
    ctx.velocity.0 = out.projected_velocity;
}

fn is_crossing_step(time: &Time, ctx: &CtxItem) -> bool {
    ctx.state.crane.is_none()
        && ctx.state.mantle.is_none()
        && ctx.state.step_crossing.elapsed() <= time.delta().mul_f32(STEP_CROSSING_GRACE_TICKS)
}

fn snap_to_ground(
    time: &Time,
    move_and_slide: &MoveAndSlide,
    ctx: &mut CtxItem,
    transform: &mut Transform,
) {
    let cast_dir = Vec3::Y;
    let cast_len = ctx.cfg.ground_distance;

    let hit = cast_move(cast_dir * cast_len, move_and_slide, ctx, transform);
    let up_dist = hit.map(|h| h.distance).unwrap_or(cast_len);
    let start = transform.translation + cast_dir * up_dist;
    let cast_dir = Vec3::NEG_Y;
    let cast_len = up_dist + ctx.cfg.step_size;

    let orig_pos = transform.translation;

    transform.translation = start;
    let hit = cast_move(cast_dir * cast_len, move_and_slide, ctx, transform);
    transform.translation = orig_pos;

    let Some(hit) = hit else {
        return;
    };
    if hit.intersects() || hit.normal1.y < ctx.cfg.min_walk_cos {
        return;
    }
    if hit.distance <= ctx.cfg.ground_distance {
        return;
    }
    // Ground snapping must not undo a validated step before the collider center
    // reaches the top surface.
    if is_crossing_step(time, ctx) {
        return;
    }
    let original_position = transform.translation;
    transform.translation = start + cast_dir * hit.distance;
    if original_position.y - transform.translation.y > ctx.cfg.step_down_detection_distance {
        ctx.state.last_step_down.reset();
    }
    depenetrate_character(move_and_slide, ctx, transform);
}

fn closest_wall_normal(
    dist: f32,
    move_and_slide: &MoveAndSlide,
    ctx: &CtxItem,
    transform: &mut Transform,
) -> Option<(Entity, Vec3, Dir3)> {
    let mut closest_wall: Option<(Entity, ContactPoint, Dir3)> = None;
    move_and_slide.intersections(
        ctx.derived.collider(&ctx.state),
        transform.translation,
        transform.rotation,
        dist + ctx.cfg.move_and_slide.skin_width,
        &ctx.cfg.filter,
        |entity, contact_point, normal| {
            if normal.y.abs() < ctx.cfg.min_walk_cos
                && !closest_wall
                    .is_some_and(|(_, point, _)| point.penetration >= contact_point.penetration)
            {
                closest_wall = Some((entity, *contact_point, normal));
            }
            true
        },
    );
    closest_wall.map(|(entity, point, normal)| (entity, point.point, normal))
}

fn update_grounded(
    move_and_slide: &MoveAndSlide,
    colliders: &Query<ColliderComponents>,
    rigid_bodies: &Query<RigidBodyComponents, Without<CharacterController>>,
    time: &Time,
    ctx: &mut CtxItem,
    transform: &mut Transform,
) {
    if ctx.water.level > WaterLevel::Feet {
        set_grounded(None, colliders, rigid_bodies, time, ctx, transform);
        return;
    }
    if ctx.state.crane.is_some() || ctx.state.mantle.is_some() {
        ctx.state.grounded = None;
        return;
    }
    // TODO: reset surface friction here for some reason? something something water

    let y_vel = ctx.velocity.y;
    let moving_up = y_vel > 0.0;
    let mut moving_up_rapidly = y_vel > ctx.cfg.unground_speed;
    if moving_up_rapidly && ctx.state.grounded.is_some() {
        let ground_entity_y_vel = ctx.state.platform_velocity.y;
        moving_up_rapidly = (y_vel - ground_entity_y_vel) > ctx.cfg.unground_speed;
    }

    let is_on_ladder = false;
    if moving_up_rapidly || (moving_up && is_on_ladder) {
        set_grounded(None, colliders, rigid_bodies, time, ctx, transform);
    } else {
        let cast_dir = Dir3::NEG_Y;
        let cast_dist = if ctx.state.platform_velocity.y < 0.0 {
            ctx.cfg.ground_distance - ctx.state.platform_velocity.y * time.delta_secs()
        } else {
            ctx.cfg.ground_distance
        };
        let hit = cast_move(cast_dir * cast_dist, move_and_slide, ctx, transform);
        if let Some(hit) = hit
            && hit.normal1.y >= ctx.cfg.min_walk_cos
        {
            set_grounded(hit, colliders, rigid_bodies, time, ctx, transform);
        } else {
            set_grounded(None, colliders, rigid_bodies, time, ctx, transform);
        }
    }
    // TODO: fire ground changed event
}

#[must_use]
fn cast_move(
    movement: Vec3,
    move_and_slide: &MoveAndSlide,
    ctx: &CtxItem,
    transform: &mut Transform,
) -> Option<MoveHitData> {
    move_and_slide.cast_move(
        ctx.derived.collider(&ctx.state),
        transform.translation,
        transform.rotation,
        movement,
        ctx.cfg.move_and_slide.skin_width,
        &ctx.cfg.filter,
    )
}

#[must_use]
fn cast_move_hands(
    movement: Vec3,
    move_and_slide: &MoveAndSlide,
    ctx: &CtxItem,
    transform: &mut Transform,
) -> Option<MoveHitData> {
    move_and_slide.cast_move(
        &ctx.derived.hand_collider,
        transform.translation,
        transform.rotation,
        movement,
        ctx.cfg.move_and_slide.skin_width,
        &ctx.cfg.filter,
    )
}

fn set_grounded(
    new_ground: impl Into<Option<MoveHitData>>,
    colliders: &Query<ColliderComponents>,
    rigid_bodies: &Query<RigidBodyComponents, Without<CharacterController>>,
    time: &Time,
    ctx: &mut CtxItem,
    transform: &mut Transform,
) {
    let new_ground = new_ground.into();
    let old_ground = ctx.state.grounded;

    if new_ground.is_none()
        && let Some(old_ground) = old_ground
        && let Ok(platform) = colliders.get(old_ground.entity)
    {
        calculate_platform_movement(
            old_ground.point1,
            &platform,
            rigid_bodies,
            time,
            ctx,
            transform,
        );
    } else if let Some(new_ground) = new_ground
        && let Ok(platform) = colliders.get(new_ground.entity)
    {
        calculate_platform_movement(
            new_ground.point1,
            &platform,
            rigid_bodies,
            time,
            ctx,
            transform,
        );
    }

    ctx.state.grounded = new_ground;
    if ctx.state.grounded.is_some() {
        ctx.state.mantle = None;
    }

    if ctx.state.grounded.is_some() {
        ctx.velocity.y = 0.0;
    }
}

fn calculate_platform_movement(
    ground: Vec3,
    platform: &ColliderComponentsReadOnlyItem,
    rigid_bodies: &Query<RigidBodyComponents, Without<CharacterController>>,
    time: &Time,
    ctx: &mut CtxItem,
    transform: &Transform,
) {
    let mut touch_point = transform.translation;
    touch_point.y = ground.y;
    let (platform_movement, platform_angular_velocity) =
        platform_point_movement(touch_point, platform, rigid_bodies, time);
    ctx.state.platform_velocity = platform_movement / time.delta_secs();
    ctx.state.platform_angular_velocity = platform_angular_velocity;
}

fn platform_point_movement(
    point: Vec3,
    platform: &ColliderComponentsReadOnlyItem,
    rigid_bodies: &Query<RigidBodyComponents, Without<CharacterController>>,
    time: &Time,
) -> (Vec3, Vec3) {
    // Velocity, center of mass, and the body frame live on the rigid body. The
    // hit collider can be a child that carries only a pose.
    let body = rigid_bodies.get(platform.body.body).ok();
    let body_pos = body.as_ref().map(|b| b.pos.0).unwrap_or(platform.pos.0);
    let body_rot = body.as_ref().map(|b| b.rot.0).unwrap_or(platform.rot.0);
    let platform_com = body
        .as_ref()
        .and_then(|b| b.com.map(|c| c.0))
        .or_else(|| platform.com.map(|c| c.0))
        .unwrap_or(Vec3::ZERO);
    let platform_lin_vel = body
        .as_ref()
        .and_then(|b| b.lin_vel.map(|v| v.0))
        .or_else(|| platform.lin_vel.map(|v| v.0))
        .unwrap_or(Vec3::ZERO);
    let platform_ang_vel = body
        .as_ref()
        .and_then(|b| b.ang_vel.map(|v| v.0))
        .or_else(|| platform.ang_vel.map(|v| v.0))
        .unwrap_or(Vec3::ZERO);

    let center_of_mass = body_rot * platform_com + body_pos;
    let platform_transform = Transform::IDENTITY
        .with_translation(center_of_mass)
        .with_rotation(body_rot);
    let next_platform_transform = Transform::IDENTITY
        .with_translation(center_of_mass + platform_lin_vel * time.delta_secs())
        .with_rotation(Quat::from_scaled_axis(platform_ang_vel * time.delta_secs()) * body_rot);
    let movement = next_platform_transform.transform_point(
        platform_transform
            .compute_affine()
            .inverse()
            .transform_point3(point),
    ) - point;
    (movement, platform_ang_vel)
}

fn friction(
    time: &Time,
    colliders: &Query<ColliderComponents>,
    rigid_bodies: &Query<RigidBodyComponents, Without<CharacterController>>,
    default_friction: &DefaultFriction,
    ctx: &mut CtxItem,
) {
    let speed = if ctx.state.grounded.is_some() {
        ctx.velocity.xz().length()
    } else if ctx.water.level > WaterLevel::Feet {
        ctx.velocity.length()
    } else {
        return;
    };
    if speed < 0.001 {
        return;
    }

    let surface_friction =
        // use ground friction if grounded
        ctx.state.grounded
            .map(|grounded| {
                colliders
                    .get(grounded.entity)
                    .ok()
                    .and_then(|ground|
                        ground.friction.or_else(||
                            rigid_bodies
                                .get(ground.body.body)
                                .ok()
                                .and_then(|ridid_body| ridid_body.friction)
                        )
                    )
                    .unwrap_or(&default_friction.0)
            })
            // use the air friction if not grounded
            .unwrap_or(&ctx.cfg.air_friction).dynamic_coefficient;

    let friction = ctx.cfg.friction_hz * surface_friction;
    let control = f32::max(speed, ctx.cfg.stop_speed);
    let speed_drop = control * friction * time.delta_secs();

    let mut new_speed = (speed - speed_drop).max(0.0);
    if new_speed != speed {
        new_speed /= speed;
        ctx.velocity.0 *= new_speed;
    }
}

fn handle_tac(
    wish_velocity: Vec3,
    time: &Time,
    move_and_slide: &MoveAndSlide,
    ctx: &mut CtxItem,
    transform: &mut Transform,
) -> Option<Vec3> {
    if ctx.state.mantle.is_some() {
        return None;
    }
    let tac_time = ctx.input.tac.clone()?;
    if tac_time.elapsed() > ctx.cfg.tac_input_buffer {
        return None;
    }
    if wish_velocity.length_squared() < 0.1 || ctx.state.last_tac.elapsed() < ctx.cfg.tac_cooldown {
        return None;
    }
    let normal = cast_move(
        ctx.velocity.0 * time.delta_secs(),
        move_and_slide,
        ctx,
        transform,
    )
    .or_else(|| {
        cast_move(
            wish_velocity * time.delta_secs(),
            move_and_slide,
            ctx,
            transform,
        )
    })?
    .normal1;
    // Don't tac off of ceilings/overhangs
    if normal.y < -0.01 {
        return None;
    }
    let wish_unit = wish_velocity.normalize();
    let wish_dot = wish_unit.dot(normal);
    if -wish_dot > ctx.cfg.max_tac_cos {
        return None;
    }
    // Cancel velocity that would be lost to move_and_slide if tac is buffered
    let vel_dot = ctx.velocity.0.dot(normal).min(0.0);
    ctx.velocity.0 -= vel_dot * normal;
    let groundedness = ctx.state.tac_velocity.max(vel_dot).min(1.0);
    ctx.state.tac_velocity = 0.0;
    let flat_normal = Vec3::new(normal.x, 0.0, normal.z);
    let tac_wish = wish_unit - (wish_dot.min(0.0) - 1.0) * flat_normal;
    let tac_dir = (Vec3::Y * ctx.cfg.tac_jump_factor + tac_wish).normalize();
    Some(tac_dir * groundedness * ctx.cfg.tac_power)
}

fn handle_ledge_jump_dir(ctx: &mut CtxItem, body_position: Vec3) -> Option<Vec3> {
    if ctx.state.mantle.as_ref().is_none_or(|mantle| {
        !is_mantle_attached(body_position, mantle, mantle_follow_tolerance(ctx.cfg))
    }) || ctx
        .input
        .mantled
        .as_ref()
        .is_some_and(|mantle| mantle.elapsed() <= ctx.cfg.mantle_input_buffer)
        || ctx
            .input
            .craned
            .as_ref()
            .is_some_and(|crane| crane.elapsed() <= ctx.cfg.crane_input_buffer)
        || ctx
            .input
            .jumped
            .as_ref()
            .is_none_or(|jump| jump.elapsed() > ctx.cfg.jump_input_buffer)
    {
        return None;
    }
    let fwd = forward(ctx.state.orientation);
    let flat_fwd = Dir3::new(vec3(fwd.x, 0.0, fwd.z)).ok()?;
    let tac_dir = if ctx.input.last_movement.unwrap_or_default().y >= 0.0 {
        Dir3::new(Vec3::Y * ctx.cfg.ledge_jump_factor + *flat_fwd).ok()?
    } else {
        Dir3::NEG_Y
    };
    ctx.state.mantle = None;
    Some(tac_dir * ctx.cfg.ledge_jump_power)
}

fn handle_jump(
    wish_velocity: Vec3,
    time: &Time,
    colliders: &Query<ColliderComponents>,
    rigid_bodies: &Query<RigidBodyComponents, Without<CharacterController>>,
    move_and_slide: &MoveAndSlide,
    ctx: &mut CtxItem,
    transform: &mut Transform,
) {
    // Handle tic tacs when we're in the air beyond coyote-time.
    let jumpdir =
        if ctx.state.grounded.is_none() && ctx.state.last_ground.elapsed() > ctx.cfg.coyote_time {
            if let Some(tac_dir) = handle_tac(wish_velocity, time, move_and_slide, ctx, transform) {
                tac_dir
            } else if let Some(ledge_jump_dir) = handle_ledge_jump_dir(ctx, transform.translation) {
                ledge_jump_dir
            } else {
                return;
            }
        } else {
            let Some(jump_time) = ctx.input.jumped.clone() else {
                return;
            };
            if jump_time.elapsed() > ctx.cfg.jump_input_buffer {
                return;
            }
            set_grounded(None, colliders, rigid_bodies, time, ctx, transform);
            // set last_ground to coyote time to make it not jump again after jumping
            // ungrounds us
            ctx.state.last_ground.set_elapsed(ctx.cfg.coyote_time);
            Vec3::Y
        };
    ctx.state.last_tac.reset();
    ctx.state.step_crossing.set_elapsed(Duration::MAX);

    ctx.input.jumped = None;
    ctx.input.tac = None;

    // TODO: read ground's jump factor
    let ground_factor = 1.0;
    // d = 0.5 * g * t^2		- distance traveled with linear accel
    // t = sqrt(2.0 * 45 / g)	- how long to fall 45 units
    // v = g * t				- velocity at the end (just invert it to jump up that high)
    // v = g * sqrt(2.0 * 45 / g )
    // v^2 = g * g * 2.0 * 45 / g
    // v = sqrt( g * 2.0 * 45 )
    let fl_mul = (2.0 * ctx.cfg.gravity * ctx.cfg.jump_height).sqrt();
    ctx.velocity.0 += jumpdir * ground_factor * fl_mul + Vec3::Y * ctx.state.platform_velocity.y;
    if let Some(crane_input) = ctx.input.craned.as_mut() {
        crane_input
            .tick((ctx.cfg.crane_input_buffer - ctx.cfg.jump_crane_chain_time).max(Duration::ZERO));
    }

    // TODO: Trigger jump event
}

fn start_gravity(time: &Time, ctx: &mut CtxItem) {
    ctx.velocity.y += (ctx.state.platform_velocity.y - ctx.cfg.gravity * 0.5) * time.delta_secs();
    ctx.state.platform_velocity.y = 0.0;

    validate_velocity(ctx);
}

fn finish_gravity(time: &Time, ctx: &mut CtxItem) {
    ctx.velocity.y -= ctx.cfg.gravity * 0.5 * time.delta_secs();
    validate_velocity(ctx);
}

fn validate_velocity(ctx: &mut CtxItem) {
    for i in 0..3 {
        if !ctx.velocity[i].is_finite() {
            warn!(
                "velocity[{i}] is not finite: {}, setting to 0",
                ctx.velocity[i]
            );
            ctx.velocity[i] = 0.0;
        }
    }
    ctx.velocity.0 = ctx.velocity.clamp_length(0.0, ctx.cfg.max_speed);
}

#[must_use]
fn calculate_wish_velocity(ctx: &CtxItem) -> Vec3 {
    let movement = ctx.input.last_movement.unwrap_or_default();
    let mut forward = forward(ctx.state.orientation);
    forward.y = 0.0;
    forward = forward.normalize_or_zero();
    let mut right = right(ctx.state.orientation);
    right.y = 0.0;
    right = right.normalize_or_zero();

    let wish_vel = movement.y * forward + movement.x * right;
    let wish_dir = wish_vel.normalize_or_zero();

    // clamp the speed lower if ducking
    let speed = if ctx.state.crouching {
        ctx.cfg.speed * ctx.cfg.crouch_speed_scale
    } else {
        ctx.cfg.speed
    };
    wish_dir * speed
}

#[must_use]
fn calculate_3d_wish_velocity(ctx: &CtxItem) -> Vec3 {
    let movement = ctx.input.last_movement.unwrap_or_default();
    let forward = forward(ctx.state.orientation);
    let right = right(ctx.state.orientation);

    let wish_vel = movement.y * forward + movement.x * right;
    let wish_dir = wish_vel.normalize_or_zero();

    // clamp the speed lower if ducking
    let speed = if ctx.state.crouching {
        ctx.cfg.speed * ctx.cfg.crouch_speed_scale
    } else {
        ctx.cfg.speed
    };
    wish_dir * speed
}

fn cancel_mantle_on_crouch(ctx: &mut CtxItem) {
    if cancel_mantle_state_on_crouch(&mut ctx.input, &mut ctx.state) {
        ctx.velocity.0 = Vec3::ZERO;
    }
}

fn cancel_mantle_state_on_crouch(
    input: &mut AccumulatedInput,
    state: &mut CharacterControllerState,
) -> bool {
    if !input.crouched {
        return false;
    }

    input.craned = None;
    input.mantled = None;
    if state.mantle.take().is_none() {
        return false;
    }

    state.platform_velocity = Vec3::ZERO;
    state.platform_angular_velocity = Vec3::ZERO;
    true
}

fn handle_crouching(
    move_and_slide: &MoveAndSlide,
    waters: &Query<Entity>,
    ctx: &mut CtxItem,
    transform: &mut Transform,
) {
    if ctx.input.crouched {
        ctx.state.crouching = true;
    } else if ctx.state.crouching {
        // try to stand up
        ctx.state.crouching = false;
        let is_intersecting = is_intersecting(move_and_slide, waters, ctx, transform);
        ctx.state.crouching = is_intersecting;
    }
}

#[must_use]
fn is_intersecting(
    move_and_slide: &MoveAndSlide,
    waters: &Query<Entity>,
    ctx: &CtxItem,
    transform: &mut Transform,
) -> bool {
    let mut intersecting = false;
    // No need to worry about skin width, depenetration will take care of it.
    // If we used skin width, we could not stand up if we are closer than skin width
    // to the ground, which happens when going under a slope.
    move_and_slide.spatial_query.shape_intersections_callback(
        ctx.derived.collider(&ctx.state),
        transform.translation,
        transform.rotation,
        &ctx.cfg.filter,
        |e| {
            if waters.contains(e) {
                return true;
            }
            intersecting = true;
            false
        },
    );
    intersecting
}

pub(crate) fn spin_character_look(
    mut kccs: Query<(&CharacterControllerState, &mut CharacterLook)>,
    time: Res<Time>,
) {
    for (state, mut look) in &mut kccs {
        if state.grounded.is_none() {
            continue;
        }
        // Note: we're doing this using Quats (instead of just adding to the yaw) to
        // avoid dealing wrap around of angles.
        *look = CharacterLook::from_quat(
            Quat::from_rotation_y(state.platform_angular_velocity.y * time.delta_secs())
                * look.to_quat(),
        );
    }
}

/// Convenience for getting the forward vector corresponding to an orientation.
#[must_use]
pub(crate) fn forward(orientation: Quat) -> Vec3 {
    orientation * Vec3::NEG_Z
}

fn is_facing_mantle(orientation: Quat, wall_normal: Dir3, min_cos: f32) -> bool {
    let facing = forward(orientation);
    let Some(facing) = vec3(facing.x, 0.0, facing.z).try_normalize() else {
        return false;
    };
    let Some(toward_wall) = vec3(-wall_normal.x, 0.0, -wall_normal.z).try_normalize() else {
        return false;
    };
    facing.dot(toward_wall) >= min_cos
}

/// Convenience for getting the right vector corresponding to an orientation.
#[must_use]
pub(crate) fn right(orientation: Quat) -> Vec3 {
    orientation * Vec3::X
}

#[cfg(test)]
mod tests {
    use std::f32::consts::PI;

    use bevy_time::Stopwatch;

    use super::*;

    const RADIUS: f32 = 0.3;
    const STANDING_SEGMENT_LENGTH: f32 = 0.643_145;
    const STANDING_HEIGHT: f32 = STANDING_SEGMENT_LENGTH + RADIUS * 2.0;

    #[test]
    fn crouching_uses_standing_acceleration_magnitude() {
        let standing = acceleration_delta(3.0, 0.0, 3.0, 8.0, 1.0 / 64.0);
        let crouching = acceleration_delta(2.0, 0.0, 3.0, 8.0, 1.0 / 64.0);

        assert!((standing - crouching).abs() < 1.0e-6);
        assert_eq!(acceleration_delta(2.0, 0.0, 3.0, 8.0, 1.0), 2.0);
    }

    #[test]
    fn traversal_defaults_define_mantle_and_crane_transition_timing() {
        let controller = CharacterController::default();

        assert_eq!(controller.mantle_speed, 5.0);
        assert_eq!(
            controller.crane_contact_duration,
            Duration::from_millis(200)
        );
        assert_eq!(controller.crane_waist_height, 0.0);
    }

    #[test]
    fn crane_support_uses_a_strict_waist_height_boundary() {
        let body_position = Vec3::new(0.0, 2.0, 0.0);
        let waist_height = 1.0;

        assert_eq!(
            crane_support(Vec3::new(0.0, 3.0, 0.0), body_position, waist_height),
            CraneSupport::Foot
        );
        assert_eq!(
            crane_support(
                Vec3::new(0.0, 3.0 + 1.0e-5, 0.0),
                body_position,
                waist_height,
            ),
            CraneSupport::Hands
        );
    }

    #[test]
    fn traversal_cooldown_is_shared_for_cranes_and_mantles() {
        let controller = CharacterController::default();
        let mut state = CharacterControllerState {
            last_traversal: Stopwatch::new(),
            ..default()
        };

        assert_eq!(
            controller.traversal_cooldown,
            std::time::Duration::from_millis(100)
        );
        assert!(!can_start_traversal(&controller, &state));
        state
            .last_traversal
            .tick(std::time::Duration::from_millis(99));
        assert!(!can_start_traversal(&controller, &state));
        state
            .last_traversal
            .tick(std::time::Duration::from_millis(1));
        assert!(can_start_traversal(&controller, &state));
    }

    #[test]
    fn mantle_to_crane_transition_reaches_from_the_hanging_body() {
        let controller = CharacterController::default();
        let airborne = CharacterControllerState::default();
        let mantling = CharacterControllerState {
            mantle: Some(MantleState {
                ledge_position: Vec3::Y,
                body_offset_from_ledge: Vec3::NEG_Y,
                ledge_entity: Entity::PLACEHOLDER,
                wall_normal: Dir3::Z,
                look_yaw_offset: 0.0,
                attachment_velocity: None,
                attachment_follow_error: 0.0,
            }),
            ..default()
        };

        assert_eq!(crane_reach_for_state(&airborne), CraneReach::ArmBase);
        let reach = crane_reach_for_state(&mantling);
        assert_eq!(reach, CraneReach::Mantle);
        assert!(
            crane_height(&controller, reach, &mantling, 0.9) > controller.grounded_crane_height
        );
    }

    #[test]
    fn grounded_mantle_reach_includes_jump_height() {
        let controller = CharacterController::default();
        let airborne = mantle_cast_height(&controller, false);
        let grounded = mantle_cast_height(&controller, true);

        assert!(grounded > airborne);
        assert!((grounded - airborne - controller.jump_height).abs() < 1.0e-6);
    }

    #[test]
    fn idle_traversal_uses_the_body_facing_direction() {
        assert_eq!(
            traversal_wish_velocity(Vec3::ZERO, Quat::IDENTITY, 3.0),
            Vec3::NEG_Z * 3.0
        );
        assert_eq!(
            traversal_wish_velocity(Vec3::X * 2.0, Quat::IDENTITY, 3.0),
            Vec3::X * 2.0
        );
    }

    #[test]
    fn mantle_crane_wish_points_into_the_wall() {
        assert!(
            mantle_crane_wish_velocity(Dir3::Z, 3.0)
                .expect("horizontal wall should produce a crane wish")
                .abs_diff_eq(Vec3::NEG_Z * 3.0, 1.0e-6)
        );
    }

    #[test]
    fn mantle_begins_above_the_selected_crane_reach() {
        let controller = CharacterController::default();
        let standing_body_height = 0.9;

        for is_grounded in [false, true] {
            let boundary =
                crane_reach_in_mantle_frame(&controller, standing_body_height, is_grounded);
            assert!(!is_above_crane_reach(
                boundary,
                &controller,
                standing_body_height,
                is_grounded,
            ));
            assert!(is_above_crane_reach(
                boundary + 1.0e-3,
                &controller,
                standing_body_height,
                is_grounded,
            ));
        }

        assert!(
            crane_reach_in_mantle_frame(&controller, standing_body_height, true)
                > crane_reach_in_mantle_frame(&controller, standing_body_height, false)
        );
    }

    #[test]
    fn mantle_contact_projects_the_top_hit_onto_the_wall_edge() {
        let wall_position = Vec3::new(0.0, 0.5, 2.0);
        let top_position = Vec3::new(0.25, 1.5, 1.7);
        let ledge = mantle_ledge_position(wall_position, Dir3::Z, top_position)
            .expect("finite contacts should define a ledge");

        assert!(ledge.abs_diff_eq(Vec3::new(0.25, 1.5, 2.0), 1.0e-6));
    }

    #[test]
    fn mantle_body_offset_uses_fixed_wall_clearance_and_height() {
        let offset = mantle_body_offset(Dir3::Z, 0.315, -1.1)
            .expect("finite mantle geometry should define an offset");

        assert!(offset.abs_diff_eq(Vec3::new(0.0, -1.1, 0.315), 1.0e-6));
        assert!(mantle_body_offset(Dir3::Z, 0.315, f32::NAN).is_none());
    }

    #[test]
    fn mantle_requires_body_to_face_within_thirty_degrees() {
        let min_cos = 30.0_f32.to_radians().cos();

        assert!(is_facing_mantle(Quat::IDENTITY, Dir3::Z, min_cos));
        assert!(is_facing_mantle(
            Quat::from_rotation_y(29.0_f32.to_radians()),
            Dir3::Z,
            min_cos,
        ));
        assert!(!is_facing_mantle(
            Quat::from_rotation_y(31.0_f32.to_radians()),
            Dir3::Z,
            min_cos,
        ));
        assert!(!is_facing_mantle(
            Quat::from_rotation_y(PI),
            Dir3::Z,
            min_cos,
        ));
    }

    #[test]
    fn separate_static_bodies_can_form_one_mantle_ledge() {
        let ledge = Entity::from_raw_u32(1).expect("test entity index should be valid");
        let surface = Entity::from_raw_u32(2).expect("test entity index should be valid");

        assert!(mantle_surface_bodies_are_compatible(
            ledge,
            surface,
            RigidBody::Static,
            RigidBody::Static,
        ));
        assert!(mantle_surface_bodies_are_compatible(
            ledge,
            ledge,
            RigidBody::Kinematic,
            RigidBody::Dynamic,
        ));
        assert!(!mantle_surface_bodies_are_compatible(
            ledge,
            surface,
            RigidBody::Kinematic,
            RigidBody::Kinematic,
        ));
    }

    #[test]
    fn mantle_acceleration_limit_uses_attachment_point_velocity() {
        assert!(!exceeds_mantle_acceleration(
            Vec3::ZERO,
            Vec3::X * 0.5,
            0.1,
            6.0,
        ));
        assert!(exceeds_mantle_acceleration(
            Vec3::ZERO,
            Vec3::X * 0.5,
            0.1,
            4.0,
        ));
        assert!(exceeds_mantle_acceleration(Vec3::ZERO, Vec3::X, 0.0, 10.0,));
    }

    #[test]
    fn mantle_attachment_is_defined_by_geometric_tolerance() {
        let mantle = MantleState {
            ledge_position: Vec3::Y,
            body_offset_from_ledge: Vec3::NEG_Y,
            ledge_entity: Entity::PLACEHOLDER,
            wall_normal: Dir3::Z,
            look_yaw_offset: 0.0,
            attachment_velocity: None,
            attachment_follow_error: 0.0,
        };

        assert!(is_mantle_attached(Vec3::X * 0.03, &mantle, 0.03));
        assert!(!is_mantle_attached(Vec3::X * 0.031, &mantle, 0.03));
    }

    #[test]
    fn mantle_approach_is_speed_bounded_until_attachment() {
        let required_movement = Vec3::new(3.0, 4.0, 0.0);
        let requested = mantle_requested_movement(required_movement, Vec3::ZERO, false, 2.0, 0.1);

        assert!(requested.abs_diff_eq(required_movement.normalize() * 0.2, 1.0e-6));
        assert_eq!(
            mantle_requested_movement(required_movement, Vec3::ZERO, true, 2.0, 0.1),
            required_movement
        );

        let attachment_target_movement = Vec3::X * 0.5;
        let relative_error = Vec3::Y;
        let requested = mantle_requested_movement(
            attachment_target_movement + relative_error,
            attachment_target_movement,
            false,
            2.0,
            0.1,
        );
        assert!(requested.abs_diff_eq(attachment_target_movement + Vec3::Y * 0.2, 1.0e-6));
    }

    #[test]
    fn mantle_requires_exact_requested_displacement() {
        let requested_movement = Vec3::new(0.2, 0.0, 0.0);

        assert!(attachment_follow_error(requested_movement, requested_movement).abs() < 1.0e-6);
        assert!((attachment_follow_error(Vec3::ZERO, requested_movement) - 0.2).abs() < 1.0e-6);
        assert!(
            (attachment_follow_error(Vec3::Y * 0.1, requested_movement) - 0.05_f32.sqrt()).abs()
                < 1.0e-6
        );
        assert!(attachment_follow_error(Vec3::ZERO, Vec3::X * 0.01) < 0.03);
        assert!(attachment_follow_error(Vec3::ZERO, Vec3::X * 0.04) > 0.03);
        assert!(attachment_follow_error(Vec3::NAN, Vec3::ZERO).is_infinite());
    }

    #[test]
    fn mantle_attachment_preserves_ledge_relative_offset() {
        let mut ledge_position = Vec3::new(1.0, 2.0, 3.0);
        let mut body_offset = Vec3::new(0.5, -1.0, 0.25);
        let previous_body_target = ledge_position + body_offset;
        let body_position = previous_body_target + Vec3::Y * 0.1;
        let ledge_movement = Vec3::new(0.25, 0.5, -0.75);
        let platform_rotation = Quat::from_rotation_y(PI / 2.0);

        let (required_movement, ledge_movement) = advance_mantle_attachment(
            body_position,
            &mut ledge_position,
            &mut body_offset,
            ledge_movement,
            platform_rotation,
        );

        assert!(
            ledge_position.abs_diff_eq(Vec3::new(1.25, 2.5, 2.25), 1.0e-6),
            "ledge contact should follow platform translation"
        );
        assert!(
            body_offset.abs_diff_eq(platform_rotation * Vec3::new(0.5, -1.0, 0.25), 1.0e-6),
            "body offset should rotate with the ledge"
        );
        let body_target = ledge_position + body_offset;
        assert!(
            (body_position + required_movement).abs_diff_eq(body_target, 1.0e-6),
            "required movement should restore the fixed ledge-relative offset"
        );
        assert!(
            (previous_body_target + ledge_movement).abs_diff_eq(body_target, 1.0e-6),
            "ledge-driven movement should exclude positional correction"
        );
    }

    #[test]
    fn crouching_capsule_uses_requested_total_height_and_preserves_bottom() {
        let standing = Collider::capsule(RADIUS, STANDING_SEGMENT_LENGTH);
        let standing_aabb = standing.aabb(Vec3::ZERO, Rotation::default());
        let crouching = make_crouching_collider(&standing, STANDING_HEIGHT, 0.95);
        let crouching_aabb = crouching.aabb(Vec3::ZERO, Rotation::default());

        assert!((crouching_aabb.size().y - 0.95).abs() < 1.0e-6);
        assert!((crouching_aabb.min.y - standing_aabb.min.y).abs() < 1.0e-6);
    }

    #[test]
    fn crouching_capsule_uses_directional_support_for_wall_clearance() {
        let standing = Collider::capsule(RADIUS, STANDING_SEGMENT_LENGTH);
        let crouching = make_crouching_collider(&standing, STANDING_HEIGHT, 0.95);
        let horizontal = collider_support_distance(&crouching, Quat::IDENTITY, Dir3::X)
            .expect("crouching capsule should have horizontal support");
        let tilted = collider_support_distance(
            &crouching,
            Quat::IDENTITY,
            Dir3::new(Vec3::new(1.0, 1.0, 0.0)).expect("direction should be nonzero"),
        )
        .expect("crouching capsule should have tilted support");

        assert!((horizontal - RADIUS).abs() < 1.0e-6);
        assert!(tilted > horizontal);
    }

    #[test]
    fn mantle_body_offset_can_lower_the_character() {
        let body_position = Vec3::Y;
        let ledge_position = Vec3::Y * 1.2;
        let offset = mantle_body_offset(Dir3::Z, 0.315, -1.1)
            .expect("finite reach should define a mantle offset");

        assert!(ledge_position.y + offset.y < body_position.y);
    }

    #[test]
    fn crouch_cancels_mantle_and_clears_traversal_requests() {
        let mut input = AccumulatedInput {
            crouched: true,
            craned: Some(Stopwatch::new()),
            mantled: Some(Stopwatch::new()),
            ..default()
        };
        let mut state = CharacterControllerState {
            platform_velocity: Vec3::X,
            platform_angular_velocity: Vec3::Y,
            mantle: Some(MantleState {
                ledge_position: Vec3::Y,
                body_offset_from_ledge: Vec3::NEG_Y,
                ledge_entity: Entity::PLACEHOLDER,
                wall_normal: Dir3::Z,
                look_yaw_offset: 0.0,
                attachment_velocity: Some(Vec3::X),
                attachment_follow_error: 0.0,
            }),
            ..default()
        };

        assert!(cancel_mantle_state_on_crouch(&mut input, &mut state));
        assert!(state.mantle.is_none());
        assert_eq!(state.platform_velocity, Vec3::ZERO);
        assert_eq!(state.platform_angular_velocity, Vec3::ZERO);
        assert!(input.craned.is_none());
        assert!(input.mantled.is_none());
    }

    #[test]
    fn crouching_capsule_cannot_be_shorter_than_its_diameter() {
        let standing = Collider::capsule(RADIUS, STANDING_SEGMENT_LENGTH);
        let crouching = make_crouching_collider(&standing, STANDING_HEIGHT, 0.2);
        let crouching_aabb = crouching.aabb(Vec3::ZERO, Rotation::default());

        assert!((crouching_aabb.size().y - RADIUS * 2.0).abs() < 1.0e-6);
    }

    #[test]
    fn crouching_collider_never_expands_past_standing_height() {
        let standing = Collider::capsule(RADIUS, STANDING_SEGMENT_LENGTH);
        let crouching = make_crouching_collider(&standing, STANDING_HEIGHT, 2.0);
        let crouching_aabb = crouching.aabb(Vec3::ZERO, Rotation::default());

        assert!((crouching_aabb.size().y - STANDING_HEIGHT).abs() < 1.0e-6);
    }
}
