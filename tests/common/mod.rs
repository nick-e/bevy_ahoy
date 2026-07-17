#![allow(dead_code)]

use avian3d::{collision::collider::contact_query::contact, prelude::*};
use bevy::{
    asset::AssetPlugin,
    input::InputPlugin,
    mesh::MeshPlugin,
    prelude::*,
    time::{Stopwatch, TimeUpdateStrategy},
};
use bevy_ahoy::{CharacterControllerOutput, input::AccumulatedInput, prelude::*};
use bevy_enhanced_input::prelude::*;

pub(super) const TICK_HZ: f64 = 64.0;
const BASELINE_APPROACH_CLEARANCE: f32 = 0.235;
const CRANE_REACH_MARGIN: f32 = 0.30;
const MANTLE_CLASSIFICATION_MARGIN: f32 = 0.50;
const MANTLE_FLOOR_CLEARANCE: f32 = 0.085;
// The initial mantle cast needs a vertical wall above the capsule. Preserve the
// baseline clearance.
const MANTLE_WALL_TOP_CLEARANCE: f32 = 0.185;
const OUT_OF_REACH_MARGIN: f32 = 0.35;
const OBSTACLE_DEPTH: f32 = 2.0;
pub(super) const POSITION_EPSILON: f32 = 0.035;
pub(super) const FORWARD: Vec2 = Vec2::Y;

#[derive(Clone, Copy, Debug, PartialEq, PartialOrd)]
pub(super) struct FixtureConfig {
    pub(super) capsule_height: f32,
    pub(super) capsule_radius: f32,
    pub(super) skin_width: f32,
    pub(super) ground_height: f32,
    pub(super) jump_height: f32,
}

#[derive(Clone, Copy, Debug, PartialEq, PartialOrd)]
pub(super) struct TraversalObstacleHeights {
    pub(super) crane: f32,
    pub(super) mantle: f32,
    pub(super) out_of_reach: f32,
}

impl Default for FixtureConfig {
    fn default() -> Self {
        Self::BASELINE
    }
}

impl FixtureConfig {
    pub(super) const BASELINE: Self = Self {
        capsule_height: 1.8,
        capsule_radius: 0.3,
        skin_width: 0.015,
        ground_height: 0.0,
        jump_height: 1.8,
    };

    pub(super) fn new(
        capsule_height: f32,
        capsule_radius: f32,
        skin_width: f32,
        ground_height: f32,
        jump_height: f32,
    ) -> Self {
        assert!(capsule_height.is_finite(), "capsule height must be finite");
        assert!(capsule_radius.is_finite(), "capsule radius must be finite");
        assert!(skin_width.is_finite(), "skin width must be finite");
        assert!(ground_height.is_finite(), "ground height must be finite");
        assert!(jump_height.is_finite(), "jump height must be finite");
        assert!(capsule_radius > 0.0, "capsule radius must be positive");
        assert!(
            capsule_height > capsule_radius * 2.0,
            "capsule height must be greater than twice its radius"
        );
        assert!(
            skin_width > 0.0 && skin_width < capsule_radius,
            "skin width must be positive and less than the capsule radius"
        );
        assert!(jump_height > 0.0, "jump height must be positive");

        Self {
            capsule_height,
            capsule_radius,
            skin_width,
            ground_height,
            jump_height,
        }
    }

    pub(super) const fn standing_body_height(self) -> f32 {
        self.capsule_height * 0.5 + self.skin_width
    }

    pub(super) const fn start_y(self) -> f32 {
        self.ground_height + self.standing_body_height()
    }

    pub(super) const fn obstacle_world_height(self, relative_height: f32) -> f32 {
        self.ground_height + relative_height
    }

    pub(super) const fn wall_front_z(self) -> f32 {
        -(self.capsule_radius + self.skin_width + BASELINE_APPROACH_CLEARANCE)
    }

    pub(super) const fn mantle_follow_tolerance(self) -> f32 {
        self.skin_width * 2.0 + 1.0e-4
    }

    pub(super) fn controller(self) -> CharacterController {
        CharacterController {
            jump_height: self.jump_height,
            move_and_slide: MoveAndSlideConfig {
                skin_width: self.skin_width,
                ..default()
            },
            ..default()
        }
    }

    pub(super) fn traversal_obstacle_heights(self) -> TraversalObstacleHeights {
        let controller = self.controller();
        let crane = controller.grounded_crane_height - CRANE_REACH_MARGIN;
        let mantle = (controller.grounded_crane_height + MANTLE_CLASSIFICATION_MARGIN)
            .max(
                self.standing_body_height() - controller.mantle_body_offset_y
                    + MANTLE_FLOOR_CLEARANCE,
            )
            .max(self.capsule_height + self.skin_width + MANTLE_WALL_TOP_CLEARANCE);
        let max_mantle = self.capsule_height * 0.5 - controller.min_ledge_grab_space.half_size.y
            + controller.mantle_height
            + controller.jump_height;
        debug_assert!(
            mantle + POSITION_EPSILON < max_mantle,
            "mantle obstacle must remain below maximum mantle reach"
        );

        TraversalObstacleHeights {
            crane,
            mantle,
            out_of_reach: max_mantle + OUT_OF_REACH_MARGIN,
        }
    }
}

pub(super) const CHARACTER_RADIUS: f32 = FixtureConfig::BASELINE.capsule_radius;
const CHARACTER_HEIGHT: f32 = FixtureConfig::BASELINE.capsule_height;
pub(super) const SKIN_WIDTH: f32 = FixtureConfig::BASELINE.skin_width;
pub(super) const START_Y: f32 = FixtureConfig::BASELINE.start_y();
pub(super) const WALL_FRONT_Z: f32 = FixtureConfig::BASELINE.wall_front_z();

pub(super) struct CharacterControllerFixture {
    pub(super) app: App,
    pub(super) character: Entity,
    pub(super) obstacle: Entity,
    pub(super) config: FixtureConfig,
}

impl CharacterControllerFixture {
    pub(super) fn new(obstacle_height: f32) -> Self {
        Self::with_config(FixtureConfig::BASELINE, obstacle_height)
    }

    pub(super) fn with_config(config: FixtureConfig, obstacle_height: f32) -> Self {
        Self::with_config_and_depth(config, obstacle_height, OBSTACLE_DEPTH)
    }

    pub(super) fn with_depth(obstacle_height: f32, obstacle_depth: f32) -> Self {
        Self::with_config_and_depth(FixtureConfig::BASELINE, obstacle_height, obstacle_depth)
    }

    pub(super) fn with_config_and_depth(
        config: FixtureConfig,
        obstacle_height: f32,
        obstacle_depth: f32,
    ) -> Self {
        Self::with_obstacle(
            config,
            obstacle_height,
            obstacle_depth,
            BASELINE_APPROACH_CLEARANCE,
            RigidBody::Static,
        )
    }

    pub(super) fn with_config_and_approach_clearance(
        config: FixtureConfig,
        obstacle_height: f32,
        approach_clearance: f32,
    ) -> Self {
        Self::with_obstacle(
            config,
            obstacle_height,
            OBSTACLE_DEPTH,
            approach_clearance,
            RigidBody::Static,
        )
    }

    pub(super) fn with_body(obstacle_height: f32, rigid_body: RigidBody) -> Self {
        Self::with_obstacle(
            FixtureConfig::BASELINE,
            obstacle_height,
            OBSTACLE_DEPTH,
            BASELINE_APPROACH_CLEARANCE,
            rigid_body,
        )
    }

    fn with_obstacle(
        config: FixtureConfig,
        obstacle_height: f32,
        obstacle_depth: f32,
        approach_clearance: f32,
        rigid_body: RigidBody,
    ) -> Self {
        assert!(
            approach_clearance.is_finite() && approach_clearance >= 0.0,
            "approach clearance must be finite and nonnegative"
        );
        let mut app = Self::app();

        app.world_mut().spawn((
            RigidBody::Static,
            Collider::cuboid(20.0, 0.2, 20.0),
            Transform::from_xyz(0.0, config.ground_height - 0.1, 0.0),
        ));

        let obstacle = app
            .world_mut()
            .spawn((
                rigid_body,
                Collider::cuboid(4.0, obstacle_height, obstacle_depth),
                Transform::from_xyz(
                    0.0,
                    config.ground_height + obstacle_height * 0.5,
                    -(config.capsule_radius + config.skin_width + approach_clearance)
                        - obstacle_depth * 0.5,
                ),
            ))
            .id();

        let character = Self::spawn_character(&mut app, config);

        let mut fixture = Self {
            app,
            character,
            obstacle,
            config,
        };
        fixture.warm_up();
        fixture
    }

    pub(super) fn with_split_static_obstacle(obstacle_height: f32) -> (Self, Entity) {
        let config = FixtureConfig::BASELINE;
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
                Collider::cuboid(4.0, obstacle_height, 0.1),
                Transform::from_xyz(0.0, obstacle_height * 0.5, WALL_FRONT_Z - 0.05),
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
                    obstacle_height - 0.05,
                    WALL_FRONT_Z - 0.1 - platform_depth * 0.5,
                ),
            ))
            .id();
        let character = Self::spawn_character(&mut app, config);
        let mut fixture = Self {
            app,
            character,
            obstacle,
            config,
        };
        fixture.warm_up();
        (fixture, wall)
    }

    pub(super) fn with_moving_world(obstacle_height: f32, velocity: Vec3) -> Self {
        let config = FixtureConfig::BASELINE;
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
                Collider::cuboid(4.0, obstacle_height, OBSTACLE_DEPTH),
                Transform::from_xyz(
                    0.0,
                    obstacle_height * 0.5,
                    WALL_FRONT_Z - OBSTACLE_DEPTH * 0.5,
                ),
            ))
            .id();
        let character = Self::spawn_character(&mut app, config);
        let mut fixture = Self {
            app,
            character,
            obstacle,
            config,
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

    fn spawn_character(app: &mut App, config: FixtureConfig) -> Entity {
        app.world_mut()
            .spawn((
                config.controller(),
                Collider::capsule(
                    config.capsule_radius,
                    config.capsule_height - config.capsule_radius * 2.0,
                ),
                Transform::from_xyz(0.0, config.start_y(), 0.0),
                TraversalProbe,
            ))
            .id()
    }

    fn warm_up(&mut self) {
        for _ in 0..3 {
            self.update(Vec2::ZERO);
        }
        assert!(
            self.state().grounded.is_some(),
            "character did not settle on the floor during fixture warm-up"
        );
    }

    pub(super) fn update(&mut self, movement: Vec2) -> Vec3 {
        self.app
            .world_mut()
            .get_mut::<AccumulatedInput>(self.character)
            .expect("character should have accumulated input")
            .last_movement = Some(movement);

        self.app.update();
        self.position()
    }

    pub(super) fn request_jump(&mut self) {
        self.app
            .world_mut()
            .get_mut::<AccumulatedInput>(self.character)
            .expect("character should have accumulated input")
            .jumped = Some(Stopwatch::new());
    }

    pub(super) fn controller_mut(&mut self) -> Mut<'_, CharacterController> {
        self.app
            .world_mut()
            .get_mut::<CharacterController>(self.character)
            .expect("character should have controller config")
    }

    pub(super) fn position(&self) -> Vec3 {
        self.app
            .world()
            .get::<Position>(self.character)
            .expect("character should have an Avian position")
            .0
    }

    pub(super) fn state(&self) -> &CharacterControllerState {
        self.app
            .world()
            .get::<CharacterControllerState>(self.character)
            .expect("character should have controller state")
    }

    pub(super) fn output(&self) -> &CharacterControllerOutput {
        self.app
            .world()
            .get::<CharacterControllerOutput>(self.character)
            .expect("character should have controller output")
    }

    pub(super) fn obstacle_penetration(&self) -> Option<f32> {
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

    pub(super) fn obstacle_local_position(&self, world_position: Vec3) -> Vec3 {
        let world = self.app.world();
        let position = world
            .get::<Position>(self.obstacle)
            .expect("obstacle should have a position");
        let rotation = world
            .get::<Rotation>(self.obstacle)
            .expect("obstacle should have a rotation");
        rotation.0.inverse() * (world_position - position.0)
    }
}
