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

    fn mantle_output(&self) -> Option<MantleOutput> {
        self.output().mantle.clone()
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

    let first = fixture.tick(Vec2::ZERO, TraversalRequest::CRANE);
    assert!(
        fixture.is_craning(),
        "idle crane should start on the input tick"
    );
    assert!(
        fixture.candidate().is_none(),
        "an active crane should not also report an available traversal"
    );
    assert!(
        first.y > start.y + 0.05,
        "crane should move upward on its first tick: {start:?} -> {first:?}"
    );

    let second = fixture.tick(Vec2::ZERO, TraversalRequest::default());
    assert!(
        second.y > first.y + 0.05,
        "crane should continue upward across ticks: {first:?} -> {second:?}"
    );

    let mut previous = second;
    for _ in 0..32 {
        if !fixture.is_craning() {
            break;
        }
        let next = fixture.tick(Vec2::ZERO, TraversalRequest::default());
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
    for tick in 0..40 {
        let request = if tick == 0 {
            TraversalRequest::CRANE
        } else {
            TraversalRequest::default()
        };
        let next = fixture.tick(Vec2::ZERO, request);
        assert_close(
            next.x - previous.x,
            expected_delta,
            0.002,
            "crane platform displacement",
        );
        previous = next;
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
fn mantle_candidate_attaches_body_to_high_ledge() {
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

    let attached_position = fixture.tick(Vec2::ZERO, TraversalRequest::MANTLE);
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

    let mantle = fixture
        .state()
        .mantle
        .expect("active mantle should retain attachment state");
    let attachment_target = mantle.ledge_position + mantle.body_offset_from_ledge;
    assert_vec3_close(
        attached_position,
        attachment_target,
        POSITION_EPSILON,
        "mantled body attachment",
    );
    assert!(
        attached_position.distance(start) > 0.1,
        "mantle should move the body to its attachment: {start:?} -> {attached_position:?}"
    );

    let next_position = fixture.tick(Vec2::ZERO, TraversalRequest::default());
    assert!(
        fixture.is_mantling(),
        "mantle should persist while attached"
    );
    assert_vec3_close(
        next_position,
        attached_position,
        0.005,
        "static mantle attachment across ticks",
    );
}

#[test]
fn mantle_to_crane_press_waits_for_cooldown_instead_of_jumping() {
    let mut fixture = Fixture::new(MANTLE_LEDGE_TOP);
    let attached = fixture.tick(Vec2::ZERO, TraversalRequest::MANTLE);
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
    fixture.tick(Vec2::ZERO, TraversalRequest::MANTLE);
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
    fixture.tick(Vec2::ZERO, TraversalRequest::MANTLE);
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
