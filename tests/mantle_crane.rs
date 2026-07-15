use std::time::Duration;

use avian3d::{collision::collider::contact_query::contact, prelude::*};
use bevy::{
    asset::AssetPlugin,
    input::InputPlugin,
    mesh::MeshPlugin,
    prelude::*,
    time::{Stopwatch, TimeUpdateStrategy},
};
use bevy_ahoy::{CharacterControllerOutput, MantleOutput, input::AccumulatedInput, prelude::*};
use bevy_enhanced_input::prelude::*;

const TICK_HZ: f64 = 64.0;
const CHARACTER_RADIUS: f32 = 0.3;
const CHARACTER_HEIGHT: f32 = 1.8;
const SKIN_WIDTH: f32 = 0.015;
const START_Y: f32 = CHARACTER_HEIGHT * 0.5 + SKIN_WIDTH;
const WALL_FRONT_Z: f32 = -0.55;
const OBSTACLE_DEPTH: f32 = 2.0;
const LOW_LEDGE_TOP: f32 = 1.2;
const MANTLE_LEDGE_TOP: f32 = 2.0;
const ROTATING_MANTLE_LEDGE_TOP: f32 = 2.2;
const OUT_OF_REACH_TOP: f32 = 4.0;
const POSITION_EPSILON: f32 = 0.035;
const MANTLE_FOLLOW_TOLERANCE: f32 = SKIN_WIDTH * 2.0 + 1.0e-4;
const FORWARD: Vec2 = Vec2::Y;

#[derive(Clone, Copy, Default)]
struct TraversalRequest {
    jump: bool,
    crane: bool,
    mantle: bool,
}

impl TraversalRequest {
    const CRANE: Self = Self {
        jump: false,
        crane: true,
        mantle: false,
    };
    const MANTLE: Self = Self {
        jump: false,
        crane: false,
        mantle: true,
    };
    const BOTH: Self = Self {
        jump: false,
        crane: true,
        mantle: true,
    };
    const CRANE_AND_JUMP: Self = Self {
        jump: true,
        crane: true,
        mantle: false,
    };
}

struct Fixture {
    app: App,
    character: Entity,
    obstacle: Entity,
}

impl Fixture {
    fn new(obstacle_top: f32) -> Self {
        Self::with_obstacle(obstacle_top, OBSTACLE_DEPTH, RigidBody::Static)
    }

    fn with_depth(obstacle_top: f32, obstacle_depth: f32) -> Self {
        Self::with_obstacle(obstacle_top, obstacle_depth, RigidBody::Static)
    }

    fn with_body(obstacle_top: f32, rigid_body: RigidBody) -> Self {
        Self::with_obstacle(obstacle_top, OBSTACLE_DEPTH, rigid_body)
    }

    fn with_obstacle(obstacle_top: f32, obstacle_depth: f32, rigid_body: RigidBody) -> Self {
        let mut app = Self::app();

        app.world_mut().spawn((
            RigidBody::Static,
            Collider::cuboid(20.0, 0.2, 20.0),
            Transform::from_xyz(0.0, -0.1, 0.0),
        ));

        let obstacle = app
            .world_mut()
            .spawn((
                rigid_body,
                Collider::cuboid(4.0, obstacle_top, obstacle_depth),
                Transform::from_xyz(0.0, obstacle_top * 0.5, WALL_FRONT_Z - obstacle_depth * 0.5),
            ))
            .id();

        let character = Self::spawn_character(&mut app);

        let mut fixture = Self {
            app,
            character,
            obstacle,
        };
        fixture.warm_up();
        fixture
    }

    fn with_split_static_obstacle(obstacle_top: f32) -> (Self, Entity) {
        let mut app = Self::app();
        app.world_mut().spawn((
            RigidBody::Static,
            Collider::cuboid(20.0, 0.2, 20.0),
            Transform::from_xyz(0.0, -0.1, 0.0),
        ));
        let wall = app
            .world_mut()
            .spawn((
                RigidBody::Static,
                Collider::cuboid(4.0, obstacle_top, 0.1),
                Transform::from_xyz(0.0, obstacle_top * 0.5, WALL_FRONT_Z - 0.05),
            ))
            .id();
        let platform_depth = OBSTACLE_DEPTH - 0.1;
        let obstacle = app
            .world_mut()
            .spawn((
                RigidBody::Static,
                Collider::cuboid(4.0, 0.1, platform_depth),
                Transform::from_xyz(
                    0.0,
                    obstacle_top - 0.05,
                    WALL_FRONT_Z - 0.1 - platform_depth * 0.5,
                ),
            ))
            .id();
        let character = Self::spawn_character(&mut app);
        let mut fixture = Self {
            app,
            character,
            obstacle,
        };
        fixture.warm_up();
        (fixture, wall)
    }

    fn with_moving_world(obstacle_top: f32, velocity: Vec3) -> Self {
        let mut app = Self::app();
        let body = app
            .world_mut()
            .spawn((
                RigidBody::Kinematic,
                LinearVelocity(velocity),
                Transform::default(),
            ))
            .id();
        app.world_mut().spawn((
            ChildOf(body),
            Collider::cuboid(20.0, 0.2, 20.0),
            Transform::from_xyz(0.0, -0.1, 0.0),
        ));
        let obstacle = app
            .world_mut()
            .spawn((
                ChildOf(body),
                Collider::cuboid(4.0, obstacle_top, OBSTACLE_DEPTH),
                Transform::from_xyz(0.0, obstacle_top * 0.5, WALL_FRONT_Z - OBSTACLE_DEPTH * 0.5),
            ))
            .id();
        let character = Self::spawn_character(&mut app);
        let mut fixture = Self {
            app,
            character,
            obstacle,
        };
        fixture.warm_up();
        fixture
    }

    fn app() -> App {
        let mut app = App::new();
        app.add_plugins((
            MinimalPlugins,
            AssetPlugin::default(),
            MeshPlugin,
            TransformPlugin,
            InputPlugin,
            EnhancedInputPlugin,
            PhysicsPlugins::default(),
            AhoyPlugins::default(),
        ))
        .insert_resource(Time::<Fixed>::from_hz(TICK_HZ))
        .insert_resource(TimeUpdateStrategy::FixedTimesteps(1));
        app.finish();
        app.cleanup();
        app
    }

    fn spawn_character(app: &mut App) -> Entity {
        app.world_mut()
            .spawn((
                CharacterController {
                    move_and_slide: MoveAndSlideConfig {
                        skin_width: SKIN_WIDTH,
                        ..default()
                    },
                    ..default()
                },
                Collider::capsule(CHARACTER_RADIUS, CHARACTER_HEIGHT - CHARACTER_RADIUS * 2.0),
                Transform::from_xyz(0.0, START_Y, 0.0),
                TraversalProbe,
            ))
            .id()
    }

    fn warm_up(&mut self) {
        for _ in 0..3 {
            self.tick(Vec2::ZERO, TraversalRequest::default());
        }
        assert!(
            self.state().grounded.is_some(),
            "character did not settle on the floor during fixture warm-up"
        );
    }

    fn tick(&mut self, movement: Vec2, request: TraversalRequest) -> Vec3 {
        {
            let mut input = self
                .app
                .world_mut()
                .get_mut::<AccumulatedInput>(self.character)
                .expect("character should have accumulated input");
            input.last_movement = Some(movement);
            if request.jump {
                input.jumped = Some(Stopwatch::new());
            }
            if request.crane {
                input.craned = Some(Stopwatch::new());
            }
            if request.mantle {
                input.mantled = Some(Stopwatch::new());
            }
        }

        self.app.update();
        self.position()
    }

    fn position(&self) -> Vec3 {
        self.app
            .world()
            .get::<Position>(self.character)
            .expect("character should have an Avian position")
            .0
    }

    fn state(&self) -> &CharacterControllerState {
        self.app
            .world()
            .get::<CharacterControllerState>(self.character)
            .expect("character should have controller state")
    }

    fn output(&self) -> &CharacterControllerOutput {
        self.app
            .world()
            .get::<CharacterControllerOutput>(self.character)
            .expect("character should have controller output")
    }

    fn candidate(&self) -> Option<TraversalCandidate> {
        self.output().traversal_candidate
    }

    fn crane_output(&self) -> Option<CraneOutput> {
        self.output().crane
    }

    fn mantle_output(&self) -> Option<MantleOutput> {
        self.output().mantle.clone()
    }

    fn mantle_attachment_target(&self) -> Option<Vec3> {
        self.state()
            .mantle
            .map(|mantle| mantle.ledge_position + mantle.body_offset_from_ledge)
    }

    fn is_mantle_attached(&self) -> bool {
        self.mantle_attachment_target()
            .is_some_and(|target| self.position().distance(target) <= MANTLE_FOLLOW_TOLERANCE)
    }

    fn start_and_attach_mantle(&mut self) -> Vec3 {
        self.tick(Vec2::ZERO, TraversalRequest::MANTLE);
        for _ in 0..32 {
            if self.is_mantle_attached() {
                return self.tick(Vec2::ZERO, TraversalRequest::default());
            }
            self.tick(Vec2::ZERO, TraversalRequest::default());
        }
        panic!("mantle did not reach its attachment within 33 ticks");
    }

    fn obstacle_penetration(&self) -> Option<f32> {
        let world = self.app.world();
        let character_collider = world
            .get::<Collider>(self.character)
            .expect("character should have a collider");
        let character_position = world
            .get::<Position>(self.character)
            .expect("character should have a position");
        let character_rotation = world
            .get::<Rotation>(self.character)
            .expect("character should have a rotation");
        let obstacle_collider = world
            .get::<Collider>(self.obstacle)
            .expect("obstacle should have a collider");
        let obstacle_position = world
            .get::<Position>(self.obstacle)
            .expect("obstacle should have a position");
        let obstacle_rotation = world
            .get::<Rotation>(self.obstacle)
            .expect("obstacle should have a rotation");
        contact(
            character_collider,
            *character_position,
            *character_rotation,
            obstacle_collider,
            *obstacle_position,
            *obstacle_rotation,
            0.0,
        )
        .expect("fixture colliders should support contact queries")
        .map(|contact| contact.penetration)
    }

    fn obstacle_local_position(&self, world_position: Vec3) -> Vec3 {
        let world = self.app.world();
        let position = world
            .get::<Position>(self.obstacle)
            .expect("obstacle should have a position");
        let rotation = world
            .get::<Rotation>(self.obstacle)
            .expect("obstacle should have a rotation");
        rotation.0.inverse() * (world_position - position.0)
    }

    fn is_craning(&self) -> bool {
        has_active_crane(self.state())
    }

    fn is_mantling(&self) -> bool {
        self.state().mantle.is_some()
    }
}

fn has_active_crane(state: &CharacterControllerState) -> bool {
    state.crane.is_some()
}

fn assert_close(actual: f32, expected: f32, epsilon: f32, label: &str) {
    assert!(
        (actual - expected).abs() <= epsilon,
        "{label}: expected {expected:.4} ± {epsilon:.4}, got {actual:.4}"
    );
}

fn assert_vec3_close(actual: Vec3, expected: Vec3, epsilon: f32, label: &str) {
    assert!(
        actual.abs_diff_eq(expected, epsilon),
        "{label}: expected {expected:?} ± {epsilon:.4}, got {actual:?}"
    );
}

fn assert_wall_normal(normal: Dir3) {
    assert_vec3_close(*normal, Vec3::Z, 0.01, "wall normal");
}

#[test]
fn crane_candidate_completes_vertical_traversal_over_fixed_ticks() {
    let mut fixture = Fixture::new(LOW_LEDGE_TOP);
    let start = fixture.position();
    let candidate = fixture
        .candidate()
        .expect("low ledge should produce a traversal candidate");

    assert_eq!(candidate.kind, TraversalKind::Crane);
    assert_close(candidate.ledge_position.x, 0.0, 0.05, "candidate x");
    assert_close(
        candidate.ledge_position.y,
        LOW_LEDGE_TOP,
        POSITION_EPSILON,
        "candidate ledge height",
    );
    assert!(
        (WALL_FRONT_Z - CHARACTER_RADIUS - 0.05..=WALL_FRONT_Z + 0.05)
            .contains(&candidate.ledge_position.z),
        "candidate top contact should lie near the obstacle edge, got {:?}",
        candidate.ledge_position
    );
    assert_wall_normal(candidate.wall_normal);
    assert!(fixture.crane_output().is_none());

    let first = fixture.tick(Vec2::ZERO, TraversalRequest::CRANE);
    assert!(
        fixture.is_craning(),
        "idle crane should start on the input tick"
    );
    assert!(
        fixture.candidate().is_none(),
        "an active crane should not also report an available traversal"
    );
    assert_vec3_close(first, start, 0.005, "first crane contact position");
    let first_output = fixture
        .crane_output()
        .expect("an active crane should emit output");
    assert_eq!(first_output.support, CraneSupport::Hands);
    assert_eq!(first_output.phase, CranePhase::LedgeContact);
    assert_vec3_close(
        first_output.ledge_position,
        candidate.ledge_position,
        POSITION_EPSILON,
        "crane output ledge",
    );
    assert_wall_normal(first_output.wall_normal);

    let mut contact_ticks = 1;
    let mut previous = first;
    let mut first_vertical = None;
    for _ in 0..32 {
        assert!(fixture.is_craning(), "crane ended before vertical travel");
        let next = fixture.tick(Vec2::ZERO, TraversalRequest::default());
        let output = fixture
            .crane_output()
            .expect("every active crane tick should emit output");
        assert_eq!(output.support, CraneSupport::Hands);
        assert_vec3_close(
            output.ledge_position,
            candidate.ledge_position,
            POSITION_EPSILON,
            "retained crane output ledge",
        );
        assert_wall_normal(output.wall_normal);
        match output.phase {
            CranePhase::LedgeContact => {
                contact_ticks += 1;
                assert_vec3_close(next, previous, 0.005, "crane contact position");
                previous = next;
            }
            CranePhase::VerticalTravel => {
                assert!(
                    next.y > previous.y + 0.05,
                    "crane should rise after contact: {previous:?} -> {next:?}"
                );
                first_vertical = Some(next);
                break;
            }
            CranePhase::LedgeEntry => {
                panic!("crane entered the ledge before vertical travel")
            }
        }
    }
    let first_vertical = first_vertical.expect("crane did not begin vertical travel");
    assert!(
        contact_ticks > 1,
        "crane contact should span multiple fixed ticks"
    );

    let mut saw_ledge_entry = false;
    let mut previous = first_vertical;
    for _ in 0..32 {
        if !fixture.is_craning() {
            break;
        }
        let next = fixture.tick(Vec2::ZERO, TraversalRequest::default());
        let output = fixture
            .crane_output()
            .expect("every active crane tick should emit output");
        assert_eq!(output.support, CraneSupport::Hands);
        assert_vec3_close(
            output.ledge_position,
            candidate.ledge_position,
            POSITION_EPSILON,
            "retained crane output ledge",
        );
        assert_wall_normal(output.wall_normal);
        assert_ne!(output.phase, CranePhase::LedgeContact);
        saw_ledge_entry |= output.phase == CranePhase::LedgeEntry;
        assert!(
            next.y + POSITION_EPSILON >= previous.y,
            "crane moved downward before completion: {previous:?} -> {next:?}"
        );
        previous = next;
    }

    assert!(
        !fixture.is_craning(),
        "crane did not finish within 34 ticks"
    );
    assert!(
        !fixture.is_mantling(),
        "crane should not enter mantle state"
    );
    assert!(saw_ledge_entry, "crane did not emit ledge entry");

    let end = fixture.position();
    assert_close(
        end.y,
        LOW_LEDGE_TOP + START_Y,
        POSITION_EPSILON,
        "body height after crane",
    );
    assert!(
        end.z <= WALL_FRONT_Z - 0.25,
        "crane should carry the body onto the ledge: {start:?} -> {end:?}"
    );
    assert!(
        fixture.state().grounded.is_some(),
        "completed crane should leave the character grounded on the ledge"
    );
    assert!(
        fixture.crane_output().is_some(),
        "the final active crane tick should retain its output"
    );
    fixture.tick(Vec2::ZERO, TraversalRequest::default());
    assert!(
        fixture.crane_output().is_none(),
        "the next update should clear stale crane output"
    );
}

#[test]
fn crane_support_is_classified_once_at_start() {
    let mut fixture = Fixture::new(LOW_LEDGE_TOP);
    fixture
        .app
        .world_mut()
        .get_mut::<CharacterController>(fixture.character)
        .expect("character should have controller config")
        .crane_waist_height = 10.0;

    fixture.tick(Vec2::ZERO, TraversalRequest::CRANE);
    assert_eq!(
        fixture
            .crane_output()
            .expect("active crane should emit output")
            .support,
        CraneSupport::Foot
    );

    fixture
        .app
        .world_mut()
        .get_mut::<CharacterController>(fixture.character)
        .expect("character should have controller config")
        .crane_waist_height = -10.0;
    fixture.tick(Vec2::ZERO, TraversalRequest::default());
    assert_eq!(
        fixture
            .crane_output()
            .expect("active crane should retain output")
            .support,
        CraneSupport::Foot
    );
}

#[test]
fn crane_applies_inherited_platform_velocity_once_per_tick() {
    let platform_speed = 0.5;
    let mut fixture = Fixture::with_moving_world(LOW_LEDGE_TOP, Vec3::X * platform_speed);
    assert_close(
        fixture.state().platform_velocity.x,
        platform_speed,
        0.01,
        "inherited platform velocity",
    );

    let expected_delta = platform_speed / TICK_HZ as f32;
    let mut previous = fixture.position();
    let mut previous_ledge = None;
    for tick in 0..40 {
        let request = if tick == 0 {
            TraversalRequest::CRANE
        } else {
            TraversalRequest::default()
        };
        let next = fixture.tick(Vec2::ZERO, request);
        let output = fixture
            .crane_output()
            .expect("active crane should emit output");
        if tick == 0 {
            assert_eq!(output.phase, CranePhase::LedgeContact);
        }
        assert_close(
            next.x - previous.x,
            expected_delta,
            0.002,
            "crane platform displacement",
        );
        if let Some(previous_ledge) = previous_ledge {
            assert_close(
                output.ledge_position.x - previous_ledge,
                expected_delta,
                0.002,
                "crane ledge-contact displacement",
            );
        }
        previous = next;
        previous_ledge = Some(output.ledge_position.x);
        if !fixture.is_craning() {
            break;
        }
    }
    assert!(
        !fixture.is_craning(),
        "moving-platform crane did not finish"
    );
}

#[test]
fn crane_follows_vertical_platform_motion_during_ledge_contact() {
    let platform_speed = 0.5;
    let mut fixture = Fixture::with_moving_world(LOW_LEDGE_TOP, Vec3::Y * platform_speed);
    fixture.tick(Vec2::ZERO, TraversalRequest::CRANE);
    let mut previous_position = fixture.position();
    let mut previous_ledge = fixture
        .crane_output()
        .expect("active crane should emit output")
        .ledge_position;
    let expected_delta = platform_speed / TICK_HZ as f32;

    for _ in 0..4 {
        let next_position = fixture.tick(Vec2::ZERO, TraversalRequest::default());
        let output = fixture
            .crane_output()
            .expect("contact phase should emit crane output");
        assert_eq!(output.phase, CranePhase::LedgeContact);
        assert_close(
            next_position.y - previous_position.y,
            expected_delta,
            0.002,
            "vertical crane platform displacement",
        );
        assert_close(
            output.ledge_position.y - previous_ledge.y,
            expected_delta,
            0.002,
            "vertical crane ledge-contact displacement",
        );
        previous_position = next_position;
        previous_ledge = output.ledge_position;
    }
}

#[test]
fn crane_contact_rotates_with_the_selected_ledge() {
    let mut fixture = Fixture::with_body(LOW_LEDGE_TOP, RigidBody::Kinematic);
    let body_position_in_platform = fixture.obstacle_local_position(fixture.position());
    fixture
        .app
        .world_mut()
        .entity_mut(fixture.obstacle)
        .insert(AngularVelocity(Vec3::Y * 0.5));

    fixture.tick(Vec2::ZERO, TraversalRequest::CRANE);
    let mut maximum_normal_x = 0.0_f32;
    for _ in 0..6 {
        fixture.tick(Vec2::ZERO, TraversalRequest::default());
        let output = fixture
            .crane_output()
            .expect("rotating contact phase should emit crane output");
        assert_eq!(output.phase, CranePhase::LedgeContact);
        maximum_normal_x = maximum_normal_x.max(output.wall_normal.x.abs());
        assert_vec3_close(
            fixture.obstacle_local_position(fixture.position()),
            body_position_in_platform,
            0.005,
            "rotating crane body attachment",
        );
    }
    assert!(
        maximum_normal_x > 0.02,
        "crane output wall normal did not follow ledge rotation"
    );
}

#[test]
fn crane_cancels_if_the_wall_disappears_during_ledge_contact() {
    let (mut fixture, wall) = Fixture::with_split_static_obstacle(LOW_LEDGE_TOP);
    fixture.tick(Vec2::ZERO, TraversalRequest::CRANE);
    assert_eq!(
        fixture
            .crane_output()
            .expect("active crane should emit output")
            .phase,
        CranePhase::LedgeContact
    );

    remove_split_crane_wall(&mut fixture, wall);
    fixture.tick(Vec2::ZERO, TraversalRequest::default());

    assert!(!fixture.is_craning());
    assert!(fixture.crane_output().is_none());
}

#[test]
fn crane_cancels_if_the_wall_disappears_during_vertical_travel() {
    let (mut fixture, wall) = Fixture::with_split_static_obstacle(LOW_LEDGE_TOP);
    fixture.tick(Vec2::ZERO, TraversalRequest::CRANE);
    for _ in 0..20 {
        fixture.tick(Vec2::ZERO, TraversalRequest::default());
        if fixture
            .crane_output()
            .is_some_and(|output| output.phase == CranePhase::VerticalTravel)
        {
            break;
        }
    }
    assert_eq!(
        fixture
            .crane_output()
            .expect("active crane should emit output")
            .phase,
        CranePhase::VerticalTravel
    );

    remove_split_crane_wall(&mut fixture, wall);
    fixture.tick(Vec2::ZERO, TraversalRequest::default());

    assert!(!fixture.is_craning());
    assert!(fixture.crane_output().is_none());
}

fn remove_split_crane_wall(fixture: &mut Fixture, wall: Entity) {
    fixture.app.world_mut().entity_mut(wall).despawn();
    fixture
        .app
        .world_mut()
        .get_mut::<Position>(fixture.obstacle)
        .expect("ledge platform should have a position")
        .0
        .z -= 10.0;
}

#[test]
fn high_speed_crane_stops_at_validated_landing_depth() {
    let mut fixture = Fixture::new(LOW_LEDGE_TOP);
    fixture
        .app
        .world_mut()
        .get_mut::<CharacterController>(fixture.character)
        .expect("character should have controller config")
        .speed = 100.0;

    for tick in 0..20 {
        let request = if tick == 0 {
            TraversalRequest::CRANE
        } else {
            TraversalRequest::default()
        };
        fixture.tick(Vec2::ZERO, request);
        if !fixture.is_craning() {
            break;
        }
    }

    assert!(!fixture.is_craning());
    assert_close(
        fixture.position().z,
        WALL_FRONT_Z - CharacterController::default().min_crane_ledge_space,
        POSITION_EPSILON,
        "high-speed crane landing depth",
    );
}

#[test]
fn mantle_candidate_approaches_then_attaches_body_to_high_ledge() {
    let mut fixture = Fixture::new(MANTLE_LEDGE_TOP);
    let start = fixture.position();
    let candidate = fixture
        .candidate()
        .expect("high ledge should produce a traversal candidate");

    assert_eq!(candidate.kind, TraversalKind::Mantle);
    assert_vec3_close(
        candidate.ledge_position,
        Vec3::new(0.0, MANTLE_LEDGE_TOP, WALL_FRONT_Z),
        POSITION_EPSILON,
        "mantle candidate ledge",
    );
    assert_wall_normal(candidate.wall_normal);

    let first_position = fixture.tick(Vec2::ZERO, TraversalRequest::MANTLE);
    assert!(
        fixture.is_mantling(),
        "mantle should start on the input tick"
    );
    assert!(!fixture.is_craning(), "mantle should not enter crane state");
    assert!(
        fixture.candidate().is_none(),
        "an active mantle should not also report an available traversal"
    );

    let output = fixture
        .mantle_output()
        .expect("active mantle should emit mantle output");
    assert_eq!(output.ledge_entity, fixture.obstacle);
    assert_vec3_close(
        output.ledge_position,
        candidate.ledge_position,
        POSITION_EPSILON,
        "mantle output ledge",
    );
    assert_wall_normal(output.wall_normal);

    let attachment_target = fixture
        .mantle_attachment_target()
        .expect("active mantle should retain attachment state");
    let mantle_speed = fixture
        .app
        .world()
        .get::<CharacterController>(fixture.character)
        .expect("character should have controller config")
        .mantle_speed;
    let maximum_step = mantle_speed / TICK_HZ as f32;
    let first_step = first_position.distance(start);
    assert!(first_step > 0.01, "mantle approach did not move the body");
    assert!(
        first_step <= maximum_step + 0.005,
        "mantle approach exceeded its speed bound: {first_step:.4} > {maximum_step:.4}"
    );
    assert!(
        first_position.distance(attachment_target) > MANTLE_FOLLOW_TOLERANCE,
        "mantle attached in one tick instead of approaching"
    );
    assert_vec3_close(
        fixture.state().platform_velocity,
        Vec3::ZERO,
        0.005,
        "static ledge platform velocity during approach",
    );

    let mut previous_position = first_position;
    let mut previous_distance = first_position.distance(attachment_target);
    for _ in 0..32 {
        if fixture.is_mantle_attached() {
            break;
        }
        let next = fixture.tick(Vec2::ZERO, TraversalRequest::default());
        let next_target = fixture
            .mantle_attachment_target()
            .expect("approaching mantle should retain its target");
        let next_distance = next.distance(next_target);
        assert!(
            next.distance(previous_position) <= maximum_step + 0.005,
            "mantle approach exceeded its per-tick speed bound"
        );
        assert!(
            next_distance <= previous_distance + 1.0e-5,
            "mantle approach moved away from its attachment"
        );
        previous_position = next;
        previous_distance = next_distance;
    }
    assert!(
        fixture.is_mantle_attached(),
        "mantle did not reach its attachment"
    );
    let geometric_attachment = fixture.position();
    assert_vec3_close(
        geometric_attachment,
        fixture
            .mantle_attachment_target()
            .expect("attached mantle should retain its target"),
        MANTLE_FOLLOW_TOLERANCE,
        "geometric mantle attachment",
    );

    let attached_position = fixture.tick(Vec2::ZERO, TraversalRequest::default());
    assert!(
        fixture.is_mantling(),
        "mantle should persist while attached"
    );
    assert_vec3_close(
        attached_position,
        fixture
            .mantle_attachment_target()
            .expect("attached mantle should retain its target"),
        0.005,
        "exact mantle attachment",
    );
    let next_position = fixture.tick(Vec2::ZERO, TraversalRequest::default());
    assert_vec3_close(
        next_position,
        attached_position,
        0.005,
        "static mantle attachment across ticks",
    );
}

#[test]
fn mantle_approach_speed_is_relative_to_a_moving_ledge() {
    let platform_speed = 6.0;
    let mut fixture = Fixture::with_body(MANTLE_LEDGE_TOP, RigidBody::Kinematic);
    fixture.tick(Vec2::ZERO, TraversalRequest::MANTLE);
    assert!(fixture.is_mantling());
    assert!(!fixture.is_mantle_attached());
    fixture
        .app
        .world_mut()
        .get_mut::<CharacterController>(fixture.character)
        .expect("character should have controller config")
        .max_mantle_acceleration = 1_000.0;

    fixture
        .app
        .world_mut()
        .entity_mut(fixture.obstacle)
        .insert(LinearVelocity(Vec3::X * platform_speed));
    let previous_position = fixture.position();
    let previous_distance = previous_position.distance(
        fixture
            .mantle_attachment_target()
            .expect("moving mantle should retain its attachment target"),
    );
    let expected_platform_delta = platform_speed / TICK_HZ as f32;

    let next_position = fixture.tick(Vec2::ZERO, TraversalRequest::default());
    assert!(
        fixture.is_mantling(),
        "constant ledge motion should retain the mantle approach"
    );
    assert_close(
        fixture.state().platform_velocity.x,
        platform_speed,
        0.01,
        "moving mantle attachment velocity",
    );
    let next_target = fixture
        .mantle_attachment_target()
        .expect("moving mantle should retain its attachment target");
    let next_distance = next_position.distance(next_target);
    assert!(
        next_distance < previous_distance,
        "mantle did not close ledge-relative distance: {previous_distance:.4} -> {next_distance:.4}"
    );
    assert_close(
        next_position.x - previous_position.x,
        expected_platform_delta,
        0.005,
        "moving mantle platform displacement",
    );

    let mut previous_position = next_position;
    for _ in 0..4 {
        let next_position = fixture.tick(Vec2::ZERO, TraversalRequest::default());
        assert!(
            fixture.is_mantling(),
            "constant ledge motion should retain the mantle"
        );
        assert_close(
            next_position.x - previous_position.x,
            expected_platform_delta,
            0.005,
            "attached mantle platform displacement",
        );
        previous_position = next_position;
    }
}

#[test]
fn mantle_to_crane_press_waits_for_cooldown_instead_of_jumping() {
    let mut fixture = Fixture::new(MANTLE_LEDGE_TOP);
    let attached = fixture.start_and_attach_mantle();
    assert!(fixture.is_mantling());

    let buffered = fixture.tick(Vec2::ZERO, TraversalRequest::CRANE_AND_JUMP);
    assert!(
        fixture.is_mantling(),
        "a buffered mantle-to-crane press should retain the mantle"
    );
    assert!(!fixture.is_craning());
    assert_vec3_close(
        buffered,
        attached,
        0.005,
        "buffered mantle-to-crane attachment",
    );

    for _ in 0..16 {
        fixture.tick(Vec2::ZERO, TraversalRequest::default());
        if fixture.is_craning() {
            break;
        }
        assert!(
            fixture.is_mantling(),
            "character left the mantle before the buffered crane could start"
        );
    }

    assert!(
        fixture.is_craning(),
        "buffered crane did not start after the traversal cooldown"
    );
    assert!(
        !fixture.is_mantling(),
        "mantle should transition into crane state"
    );
}

#[test]
fn mantle_to_crane_and_ledge_jump_wait_for_geometric_attachment() {
    let mut fixture = Fixture::new(MANTLE_LEDGE_TOP);
    fixture
        .app
        .world_mut()
        .get_mut::<CharacterController>(fixture.character)
        .expect("character should have controller config")
        .mantle_speed = 2.0;

    fixture.tick(Vec2::ZERO, TraversalRequest::MANTLE);
    assert!(fixture.is_mantling());
    assert!(!fixture.is_mantle_attached());

    fixture.tick(Vec2::ZERO, TraversalRequest::CRANE_AND_JUMP);
    assert!(
        fixture.is_mantling(),
        "pre-attachment crane or ledge jump should not cancel the mantle"
    );
    assert!(!fixture.is_craning());
    assert!(!fixture.is_mantle_attached());

    for _ in 0..16 {
        if fixture.is_mantle_attached() {
            break;
        }
        fixture.tick(Vec2::ZERO, TraversalRequest::default());
        assert!(fixture.is_mantling());
        assert!(!fixture.is_craning());
    }
    assert!(
        fixture.is_mantle_attached(),
        "mantle did not attach before the crane input expired"
    );

    fixture.tick(Vec2::ZERO, TraversalRequest::default());
    assert!(
        fixture.is_craning(),
        "buffered crane should start after geometric attachment"
    );
    assert!(!fixture.is_mantling());
}

#[test]
fn shallow_high_ledge_rejects_mantle() {
    let mut fixture = Fixture::with_depth(MANTLE_LEDGE_TOP, 0.45);
    let start = fixture.position();

    assert!(
        fixture.candidate().is_none(),
        "ledge shallower than min_mantle_ledge_space should not be a candidate"
    );
    let end = fixture.tick(Vec2::ZERO, TraversalRequest::MANTLE);
    assert!(!fixture.is_mantling());
    assert!(!fixture.is_craning());
    assert_vec3_close(end, start, POSITION_EPSILON, "rejected shallow mantle");
}

#[test]
fn sufficiently_deep_high_ledge_allows_mantle() {
    let mut fixture = Fixture::with_depth(MANTLE_LEDGE_TOP, 0.6);
    assert_eq!(
        fixture.candidate().map(|candidate| candidate.kind),
        Some(TraversalKind::Mantle)
    );

    fixture.tick(Vec2::ZERO, TraversalRequest::MANTLE);
    assert!(fixture.is_mantling());
}

#[test]
fn active_mantle_keeps_the_nearest_wall() {
    let mut fixture = Fixture::new(MANTLE_LEDGE_TOP);
    fixture.start_and_attach_mantle();
    assert!(fixture.is_mantling());

    fixture.app.world_mut().spawn((
        RigidBody::Static,
        Collider::cuboid(0.1, 4.0, 4.0),
        Transform::from_xyz(0.6, 2.0, -0.5),
    ));
    fixture.tick(Vec2::ZERO, TraversalRequest::default());

    let output = fixture
        .mantle_output()
        .expect("mantle should remain attached beside a farther wall");
    assert_eq!(output.ledge_entity, fixture.obstacle);
    assert_wall_normal(output.wall_normal);
}

#[test]
fn rotating_mantle_ledge_keeps_upright_capsule_outside_the_body() {
    let mut fixture = Fixture::with_body(ROTATING_MANTLE_LEDGE_TOP, RigidBody::Kinematic);
    assert_eq!(
        fixture.candidate().map(|candidate| candidate.kind),
        Some(TraversalKind::Mantle),
        "rotating fixture should begin with a mantle candidate"
    );
    fixture.start_and_attach_mantle();
    assert!(fixture.is_mantling());
    fixture
        .app
        .world_mut()
        .get_mut::<CharacterController>(fixture.character)
        .expect("character should have controller config")
        .max_mantle_acceleration = 1_000.0;
    fixture
        .app
        .world_mut()
        .entity_mut(fixture.obstacle)
        .insert(AngularVelocity(Vec3::X * 0.5));

    let mut maximum_wall_tilt = 0.0_f32;
    for tick in 0..12 {
        fixture.tick(Vec2::ZERO, TraversalRequest::default());
        assert!(
            fixture.is_mantling(),
            "constant ledge rotation should retain a valid mantle at tick {tick}, position {:?}",
            fixture.position()
        );
        let output = fixture
            .mantle_output()
            .expect("active rotating mantle should emit output");
        maximum_wall_tilt = maximum_wall_tilt.max(output.wall_normal.y.abs());
        assert_vec3_close(
            fixture.position(),
            fixture
                .mantle_attachment_target()
                .expect("attached mantle should retain its target"),
            MANTLE_FOLLOW_TOLERANCE,
            "rotating mantle attachment",
        );
        assert!(
            fixture
                .obstacle_penetration()
                .is_none_or(|penetration| penetration <= 1.0e-4),
            "upright capsule penetrated the rotating ledge body"
        );
    }
    assert!(
        maximum_wall_tilt > 0.05,
        "fixture did not rotate the mantle wall far enough to exercise tilted support"
    );
}

#[test]
fn traversal_buffers_age_only_when_fixed_simulation_runs() {
    let mut fixture = Fixture::new(LOW_LEDGE_TOP);
    let input_entity = fixture
        .app
        .world_mut()
        .spawn(AccumulatedInput {
            craned: Some(Stopwatch::new()),
            ..default()
        })
        .id();
    *fixture.app.world_mut().resource_mut::<TimeUpdateStrategy>() =
        TimeUpdateStrategy::ManualDuration(Duration::from_secs_f64(0.5 / TICK_HZ));

    fixture.app.update();

    let elapsed = fixture
        .app
        .world()
        .get::<AccumulatedInput>(input_entity)
        .and_then(|input| input.craned.as_ref())
        .expect("test input should retain its crane buffer")
        .elapsed();
    assert_eq!(
        elapsed,
        Duration::ZERO,
        "render updates without a fixed tick must not age simulation input"
    );
}

#[test]
fn out_of_reach_ledge_rejects_crane_and_mantle() {
    let mut fixture = Fixture::new(OUT_OF_REACH_TOP);
    let start = fixture.position();

    assert!(
        fixture.candidate().is_none(),
        "out-of-reach ledge should not produce a traversal candidate"
    );

    let mut end = fixture.tick(FORWARD, TraversalRequest::BOTH);
    for _ in 0..15 {
        assert!(!fixture.is_craning(), "out-of-reach crane should not start");
        assert!(
            !fixture.is_mantling(),
            "out-of-reach mantle should not start"
        );
        assert!(
            fixture.candidate().is_none(),
            "out-of-reach ledge became a candidate while approaching"
        );
        end = fixture.tick(FORWARD, TraversalRequest::default());
    }

    assert!(!fixture.is_craning());
    assert!(!fixture.is_mantling());
    assert_close(end.y, start.y, POSITION_EPSILON, "failed traversal height");
    assert!(
        end.z < start.z - 0.05,
        "ordinary movement should still approach the wall: {start:?} -> {end:?}"
    );
    assert!(
        end.z >= WALL_FRONT_Z + CHARACTER_RADIUS + SKIN_WIDTH - POSITION_EPSILON,
        "failed traversal should not pass through the wall: {end:?}"
    );
}
