#![doc = include_str!("../readme.md")]

/// Everything you need to get started with `bevy_ahoy`
pub mod prelude {
    pub(crate) use avian3d::prelude::*;
    pub(crate) use bevy_app::prelude::*;
    pub(crate) use bevy_derive::{Deref, DerefMut};
    pub(crate) use bevy_ecs::prelude::*;
    pub(crate) use bevy_enhanced_input::prelude::*;
    pub(crate) use bevy_math::prelude::*;
    pub(crate) use bevy_reflect::prelude::*;
    pub(crate) use bevy_time::prelude::*;
    pub(crate) use bevy_transform::prelude::*;
    pub(crate) use bevy_utils::prelude::*;

    pub use crate::{
        AhoyPlugins, AhoySystems, CharacterController, CharacterControllerState, CraneOutput,
        CranePhase, CraneState, CraneSupport, TraversalCandidate, TraversalKind, TraversalProbe,
        camera::{CharacterControllerCamera, CharacterControllerCameraOf},
        input::{
            Climbdown, Crane, Crouch, GlobalMovement, Jump, Mantle, Movement, RotateCamera, SwimUp,
            Tac, YankCamera,
        },
        water::{Water, WaterLevel, WaterState},
    };
    #[cfg(feature = "pickup")]
    pub use crate::{
        PickupConfig,
        input::{DropObject, PullObject, ThrowObject},
        pickup,
    };
}

use core::time::Duration;

#[cfg(feature = "pickup")]
use avian_pickup::AvianPickupPlugin;
#[cfg(feature = "pickup")]
pub use avian_pickup::{
    self as pickup,
    prelude::{
        AvianPickupActor as PickupConfig, AvianPickupActorHoldConfig as PickupHoldConfig,
        AvianPickupActorPullConfig as PickupPullConfig,
        AvianPickupActorThrowConfig as PickupThrowConfig,
    },
};
use avian3d::character_controller::move_and_slide::MoveHitData;
use bevy_app::PluginGroupBuilder;
use bevy_ecs::{entity::MapEntities, intern::Interned, schedule::ScheduleLabel};
use bevy_time::Stopwatch;

#[cfg(feature = "pickup")]
pub use crate::pickup_glue::AhoyPickupGluePlugin;
pub use crate::{
    camera::AhoyCameraPlugin, dynamics::AhoyDynamicPlugin,
    fixed_update_utils::AhoyFixedUpdateUtilsPlugin, input::AhoyInputPlugin, kcc::AhoyKccPlugin,
    water::AhoyWaterPlugin,
};
use crate::{input::AccumulatedInput, prelude::*};

pub mod camera;
mod dynamics;
mod fixed_update_utils;
pub mod input;
mod kcc;
#[cfg(feature = "pickup")]
mod pickup_glue;
mod water;

/// Plugin group for Ahoy's internal plugins.
///
/// It requires you to add [`PhysicsPlugins`] and [`EnhancedInputPlugin`] to
/// work properly.
///
/// Also adds [`AvianPickupPlugin`] if `pickup` feature is enabled.
pub struct AhoyPlugins {
    schedule: Interned<dyn ScheduleLabel>,
}

impl AhoyPlugins {
    /// Create a new plugin group in the given schedule. The default is
    /// [`FixedPostUpdate`].
    pub fn new(schedule: impl ScheduleLabel) -> Self {
        Self {
            schedule: schedule.intern(),
        }
    }
}

impl Default for AhoyPlugins {
    fn default() -> Self {
        Self {
            schedule: FixedPostUpdate.intern(),
        }
    }
}

impl PluginGroup for AhoyPlugins {
    fn build(self) -> PluginGroupBuilder {
        let plugin = PluginGroupBuilder::start::<Self>()
            .add(AhoySchedulePlugin {
                schedule: self.schedule,
            })
            .add(AhoyCameraPlugin)
            .add(AhoyInputPlugin)
            .add(AhoyKccPlugin {
                schedule: self.schedule,
            })
            .add(AhoyWaterPlugin)
            .add(AhoyFixedUpdateUtilsPlugin)
            .add(AhoyDynamicPlugin {
                schedule: self.schedule,
            });

        #[cfg(feature = "pickup")]
        let plugin = plugin
            .add(AvianPickupPlugin::default())
            .add(AhoyPickupGluePlugin);

        plugin
    }
}

/// Plugin to setup schedule for [`AhoySystems`].
pub struct AhoySchedulePlugin {
    pub schedule: Interned<dyn ScheduleLabel>,
}

impl Plugin for AhoySchedulePlugin {
    fn build(&self, app: &mut App) {
        app.configure_sets(
            self.schedule,
            (
                AhoySystems::MoveCharacters,
                AhoySystems::ApplyForcesToDynamicRigidBodies,
            )
                .chain()
                .before(PhysicsSystems::First),
        );
    }
}

/// System set used by all systems of `bevy_ahoy`.
#[derive(SystemSet, Debug, Clone, Copy, Hash, PartialEq, Eq)]
pub enum AhoySystems {
    MoveCharacters,
    ApplyForcesToDynamicRigidBodies,
}

#[derive(Component, Clone, Reflect, PartialEq, Debug)]
#[cfg_attr(feature = "serialize", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serialize", reflect(Serialize, Deserialize))]
// Fall back to `Default` for any field left unspecified, so callers can
// deserialize a sparse config that overrides only the knobs they care about.
#[cfg_attr(feature = "serialize", serde(default))]
#[reflect(Component)]
#[require(
    AccumulatedInput,
    CharacterControllerState,
    CharacterControllerDerivedProps,
    CharacterControllerOutput,
    TranslationInterpolation,
    RigidBody = RigidBody::Kinematic,
    WaterState,
    CustomPositionIntegration,
    Transform,
    SpeculativeMargin::ZERO,
    CollidingEntities,
)]
pub struct CharacterController {
    pub crouch_height: f32,
    pub filter: SpatialQueryFilter,
    pub standing_view_height: f32,
    pub crouch_view_height: f32,
    /// Maximum downward probe distance used to retain ground contact.
    pub ground_distance: f32,
    pub step_down_detection_distance: f32,
    pub min_walk_cos: f32,
    pub stop_speed: f32,
    pub air_friction: Friction,
    pub friction_hz: f32,
    pub acceleration_hz: f32,
    pub air_acceleration_hz: f32,
    pub water_acceleration_hz: f32,
    pub water_slowdown: f32,
    pub gravity: f32,
    pub water_gravity: f32,
    /// Maximum vertical distance considered by ordinary step traversal.
    pub step_size: f32,
    /// Maximum floor-relative ledge height for grounded crane traversal.
    pub grounded_crane_height: f32,
    /// Maximum floor-relative ledge height for airborne crane traversal.
    pub airborne_crane_height: f32,
    pub crouch_speed_scale: f32,
    pub speed: f32,
    pub air_speed: f32,
    pub move_and_slide: MoveAndSlideConfig,
    pub max_speed: f32,
    pub jump_height: f32,
    pub tac_power: f32,
    pub tac_jump_factor: f32,
    pub tac_input_buffer: Duration,
    pub ledge_jump_power: f32,
    pub ledge_jump_factor: f32,
    pub max_tac_cos: f32,
    pub max_air_wish_speed: f32,
    pub tac_cooldown: Duration,
    pub unground_speed: f32,
    pub coyote_time: Duration,
    pub jump_input_buffer: Duration,
    pub jump_crane_chain_time: Duration,
    pub crane_input_buffer: Duration,
    pub mantle_input_buffer: Duration,
    /// Maximum age of a buffered climbdown request.
    pub climbdown_input_buffer: Duration,
    /// Minimum time between crane or mantle starts.
    pub traversal_cooldown: Duration,
    /// Horizontal depth beyond a blocking contact used to validate step
    /// support.
    pub min_step_ledge_space: f32,
    pub min_crane_ledge_space: f32,
    /// Minimum horizontal top-surface depth required for a mantle.
    pub min_mantle_ledge_space: f32,
    /// Maximum airborne vertical ledge cast for mantle traversal.
    pub mantle_height: f32,
    pub min_crane_cos: f32,
    pub min_mantle_cos: f32,
    /// The minimum body-forward alignment with a mantle wall.
    pub min_mantle_facing_cos: f32,
    pub crane_speed: f32,
    /// Time between crane contact acquisition and crane-relative movement.
    pub crane_contact_duration: Duration,
    /// Body-local height used to classify crane support.
    ///
    /// A ledge strictly above the body origin plus this height uses
    /// [`CraneSupport::Hands`]. Every other ledge uses [`CraneSupport::Foot`].
    pub crane_waist_height: f32,
    /// Maximum approach speed toward a mantle attachment in meters per second.
    pub mantle_speed: f32,
    /// Maximum mantle-attachment acceleration in meters per second squared.
    pub max_mantle_acceleration: f32,
    pub min_ledge_grab_space: Cuboid,
    /// Fixed vertical offset from a mantle ledge to the character body origin.
    pub mantle_body_offset_y: f32,
    pub max_ledge_grab_distance: f32,
}

impl Default for CharacterController {
    fn default() -> Self {
        Self {
            crouch_height: 1.3,
            filter: SpatialQueryFilter::default(),
            standing_view_height: 1.7,
            crouch_view_height: 1.2,
            ground_distance: 0.05,
            min_walk_cos: 40.0_f32.to_radians().cos(),
            stop_speed: 2.54,
            air_friction: Friction::default(),
            friction_hz: 12.0,
            acceleration_hz: 8.0,
            air_acceleration_hz: 12.0,
            water_acceleration_hz: 12.0,
            water_slowdown: 0.6,
            gravity: 29.0,
            water_gravity: 2.4,
            step_size: 0.7,
            crouch_speed_scale: 1.0 / 3.0,
            speed: 12.0,
            air_speed: 1.5,
            move_and_slide: MoveAndSlideConfig {
                skin_width: 0.015,
                ..default()
            },
            max_speed: 100.0,
            jump_height: 1.8,
            tac_power: 0.755,
            tac_jump_factor: 1.0,
            ledge_jump_power: 1.5,
            ledge_jump_factor: 0.8,
            tac_input_buffer: Duration::from_millis(150),
            max_tac_cos: 40.0_f32.to_radians().cos(),
            max_air_wish_speed: 0.76,
            tac_cooldown: Duration::from_millis(300),
            unground_speed: 10.0,
            step_down_detection_distance: 0.2,
            min_crane_cos: 50.0_f32.to_radians().cos(),
            min_mantle_cos: 50.0_f32.to_radians().cos(),
            min_mantle_facing_cos: 30.0_f32.to_radians().cos(),
            min_step_ledge_space: 0.2,
            min_crane_ledge_space: 0.35,
            min_mantle_ledge_space: 0.5,
            coyote_time: Duration::from_millis(100),
            jump_input_buffer: Duration::from_millis(150),
            jump_crane_chain_time: Duration::from_millis(140),
            crane_input_buffer: Duration::from_millis(200),
            mantle_input_buffer: Duration::from_millis(50),
            climbdown_input_buffer: Duration::from_millis(150),
            traversal_cooldown: Duration::from_millis(100),
            grounded_crane_height: 1.5,
            airborne_crane_height: 1.0,
            mantle_height: 1.0,
            crane_speed: 11.0,
            crane_contact_duration: Duration::from_millis(200),
            crane_waist_height: 0.0,
            mantle_speed: 5.0,
            max_mantle_acceleration: 40.0,
            min_ledge_grab_space: Cuboid::new(0.2, 0.1, 0.2),
            mantle_body_offset_y: -1.0,
            max_ledge_grab_distance: 0.3,
        }
    }
}

/// The look direction for the character.
///
/// Usually, this is populated by the camera.
#[derive(Component, Clone, Reflect, PartialEq, Debug, Default, MapEntities)]
#[cfg_attr(feature = "serialize", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serialize", reflect(Serialize, Deserialize))]
#[reflect(Component)]
pub struct CharacterLook {
    /// The yaw the character is looking at (relative to the world).
    pub yaw: f32,
    /// The pitch the character is looking at (relative to the character).
    ///
    /// For normal movement, this is not necessary, but for actions like
    /// swimming, this affects the direction the character will swim in.
    pub pitch: f32,
}

impl CharacterLook {
    /// Converts a quaternion into the corresponding look values.
    ///
    /// Usually this `quat` comes from the camera.
    pub fn from_quat(quat: Quat) -> Self {
        let (yaw, pitch, _) = quat.to_euler(EulerRot::YXZ);
        Self { yaw, pitch }
    }

    /// Applies this look direction to `quat`.
    ///
    /// This preserves the roll of `quat`.
    pub fn apply_to_quat(&self, quat: &mut Quat) {
        let (_, _, roll) = quat.to_euler(EulerRot::YXZ);
        *quat = Quat::from_euler(EulerRot::YXZ, self.yaw, self.pitch, roll);
    }

    /// Creates a [`Quat`] corresponding to this look direction.
    ///
    /// Unlike [`Self::apply_to_quat`], this does not mutate an existing
    /// [`Quat`], so there's no roll to preserve.
    pub fn to_quat(&self) -> Quat {
        Quat::from_euler(EulerRot::YXZ, self.yaw, self.pitch, 0.0)
    }
}

#[derive(Component, Clone, Reflect, PartialEq, Debug)]
#[cfg_attr(feature = "serialize", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serialize", reflect(Serialize, Deserialize))]
#[reflect(Component)]
pub struct CharacterControllerState {
    pub orientation: Quat,
    /// The velocity inherited from grounded support or an active mantle ledge.
    pub platform_velocity: Vec3,
    /// The angular velocity inherited from grounded support or an active mantle
    /// ledge.
    pub platform_angular_velocity: Vec3,
    pub grounded: Option<MoveHitData>,
    pub crouching: bool,
    pub tac_velocity: f32,
    pub last_ground: Stopwatch,
    pub last_tac: Stopwatch,
    pub last_step_up: Stopwatch,
    /// Time since the most recent ordinary step-up candidate was accepted.
    pub step_crossing: Stopwatch,
    pub last_step_down: Stopwatch,
    /// Time since the most recent crane or mantle started.
    pub last_traversal: Stopwatch,
    /// The current state of the crane, if a crane is in progress.
    pub crane: Option<CraneState>,
    /// The current state of the mantle, if a mantle is in progress.
    ///
    /// This is [`None`] if a mantle is not in progress.
    pub mantle: Option<MantleState>,
}

impl Default for CharacterControllerState {
    fn default() -> Self {
        Self {
            platform_velocity: Vec3::ZERO,
            platform_angular_velocity: Vec3::ZERO,
            orientation: Quat::IDENTITY,
            grounded: None,
            crouching: false,
            tac_velocity: 0.0,
            last_ground: max_stopwatch(),
            last_tac: max_stopwatch(),
            last_step_up: max_stopwatch(),
            step_crossing: max_stopwatch(),
            last_step_down: max_stopwatch(),
            last_traversal: max_stopwatch(),
            crane: None,
            mantle: None,
        }
    }
}

/// The body contact that supports a crane traversal.
#[derive(Clone, Copy, Debug, Eq, Hash, Ord, PartialEq, PartialOrd, Reflect)]
#[cfg_attr(feature = "serialize", derive(serde::Serialize, serde::Deserialize))]
pub enum CraneSupport {
    /// The ledge is at or below the configured waist height.
    Foot,
    /// The ledge is strictly above the configured waist height.
    Hands,
}

/// The current movement phase of a crane traversal.
#[derive(Clone, Copy, Debug, Eq, Hash, Ord, PartialEq, PartialOrd, Reflect)]
#[cfg_attr(feature = "serialize", derive(serde::Serialize, serde::Deserialize))]
pub enum CranePhase {
    /// The character has acquired contact and has not started relative
    /// movement.
    LedgeContact,
    /// The character is moving vertically to clear the ledge wall.
    VerticalTravel,
    /// The character is moving horizontally onto the ledge.
    LedgeEntry,
}

/// The state of a crane in progress.
#[derive(Clone, Copy, Reflect, PartialEq, Debug)]
#[cfg_attr(feature = "serialize", derive(serde::Serialize, serde::Deserialize))]
pub struct CraneState {
    contact_time_left: Duration,
    height_left: f32,
    move_distance_left: f32,
    direction: Dir3,
    support: CraneSupport,
    ledge_position: Vec3,
    ledge_entity: Entity,
    wall_normal: Dir3,
}

/// The state of a mantle in progress.
#[derive(Clone, Copy, Reflect, PartialEq, Debug)]
#[cfg_attr(feature = "serialize", derive(serde::Serialize, serde::Deserialize))]
pub struct MantleState {
    /// The current world-space top contact on the mantle ledge.
    pub ledge_position: Vec3,
    /// The world-space offset from the ledge contact to the character body.
    pub body_offset_from_ledge: Vec3,
    /// The collider that supplied the top contact.
    pub ledge_entity: Entity,
    /// The current world-space outward normal of the mantle wall.
    pub wall_normal: Dir3,
    /// The body yaw offset from the ledge-facing direction.
    pub look_yaw_offset: f32,
    /// The previous ledge-driven velocity of the body attachment target.
    pub attachment_velocity: Option<Vec3>,
    /// The current requested mantle displacement not realized by the character.
    pub attachment_follow_error: f32,
}

fn max_stopwatch() -> Stopwatch {
    let mut watch = Stopwatch::new();
    watch.set_elapsed(Duration::MAX);
    watch
}

/// Properties derived for a [`CharacterController`] that are constant for a
/// character.
#[derive(Component, Clone, Debug, Default)]
#[cfg_attr(feature = "serialize", derive(serde::Serialize, serde::Deserialize))]
pub struct CharacterControllerDerivedProps {
    /// The collider for the primary movement used when the character is
    /// standing.
    pub standing_collider: Collider,
    /// The collider for the primary movement used when the character is
    /// crouching.
    pub crouching_collider: Collider,
    /// The collider representing the hands for mantling.
    pub hand_collider: Collider,
}

impl CharacterControllerDerivedProps {
    pub fn collider(&self, state: &CharacterControllerState) -> &Collider {
        if state.crouching {
            &self.crouching_collider
        } else {
            &self.standing_collider
        }
    }

    pub fn pos_to_head_dist(&self, state: &CharacterControllerState) -> f32 {
        self.collider(state)
            .shape_scaled()
            .compute_local_aabb()
            .maxs
            .y
    }

    /// Returns the standing body-origin height above the character ground
    /// plane.
    pub fn standing_body_height(&self, skin_width: f32) -> f32 {
        -self
            .standing_collider
            .shape_scaled()
            .compute_local_aabb()
            .mins
            .y
            + skin_width
    }

    pub fn pos_to_feet_dist(&self, state: &CharacterControllerState) -> f32 {
        self.collider(state)
            .shape_scaled()
            .compute_local_aabb()
            .mins
            .y
    }

    pub fn radius(&self, state: &CharacterControllerState) -> f32 {
        match self.collider(state).shape_scaled().as_typed_shape() {
            avian3d::parry::shape::TypedShape::Ball(ball) => ball.radius,
            avian3d::parry::shape::TypedShape::Cuboid(cuboid) => cuboid.half_extents.max_element(),
            avian3d::parry::shape::TypedShape::Capsule(capsule) => capsule.radius,
            avian3d::parry::shape::TypedShape::Segment(segment) => segment.length() / 2.0,
            avian3d::parry::shape::TypedShape::Triangle(triangle) => triangle.circumcircle().1,
            avian3d::parry::shape::TypedShape::Voxels(voxels) => {
                voxels.local_bounding_sphere().radius()
            }
            avian3d::parry::shape::TypedShape::TriMesh(tri_mesh) => {
                tri_mesh.local_bounding_sphere().radius()
            }
            avian3d::parry::shape::TypedShape::Polyline(polyline) => {
                polyline.local_bounding_sphere().radius()
            }
            avian3d::parry::shape::TypedShape::HalfSpace(_half_space) => f32::INFINITY,
            avian3d::parry::shape::TypedShape::HeightField(height_field) => {
                height_field.local_bounding_sphere().radius()
            }
            avian3d::parry::shape::TypedShape::Compound(compound) => {
                compound.local_bounding_sphere().radius()
            }
            avian3d::parry::shape::TypedShape::ConvexPolyhedron(convex_polyhedron) => {
                convex_polyhedron.local_bounding_sphere().radius()
            }
            avian3d::parry::shape::TypedShape::Cylinder(cylinder) => cylinder.radius,
            avian3d::parry::shape::TypedShape::Cone(cone) => cone.radius,
            avian3d::parry::shape::TypedShape::RoundCuboid(round_shape) => {
                round_shape.border_radius + round_shape.inner_shape.half_extents.max_element()
            }
            avian3d::parry::shape::TypedShape::RoundTriangle(round_shape) => {
                round_shape.border_radius + round_shape.inner_shape.circumcircle().1
            }
            avian3d::parry::shape::TypedShape::RoundCylinder(round_shape) => {
                round_shape.border_radius + round_shape.inner_shape.radius
            }
            avian3d::parry::shape::TypedShape::RoundCone(round_shape) => {
                round_shape.border_radius + round_shape.inner_shape.radius
            }
            avian3d::parry::shape::TypedShape::RoundConvexPolyhedron(round_shape) => {
                round_shape.border_radius + round_shape.inner_shape.local_bounding_sphere().radius()
            }
            avian3d::parry::shape::TypedShape::Custom(shape) => {
                shape.compute_local_bounding_sphere().radius()
            }
        }
    }
}

/// Enables traversal-candidate collision probes for a character controller.
#[derive(Component, Clone, Copy, Debug, Default, Eq, PartialEq, Ord, PartialOrd, Hash, Reflect)]
#[reflect(Component)]
pub struct TraversalProbe;

/// The traversal mode available at a probed ledge.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Ord, PartialOrd, Hash, Reflect)]
#[cfg_attr(feature = "serialize", derive(serde::Serialize, serde::Deserialize))]
pub enum TraversalKind {
    /// The character can move over the ledge without hanging from it.
    Crane,
    /// The character can hang from the ledge.
    Mantle,
}

/// A ledge that the character could traverse from its current state.
#[derive(Clone, Copy, Debug, PartialEq, Reflect)]
#[cfg_attr(feature = "serialize", derive(serde::Serialize, serde::Deserialize))]
pub struct TraversalCandidate {
    /// The available traversal mode.
    pub kind: TraversalKind,
    /// The world-space position of the ledge contact.
    pub ledge_position: Vec3,
    /// The world-space outward normal of the ledge wall.
    pub wall_normal: Dir3,
}

/// Properties computed during movement useful for gameplay systems.
///
/// Note this only includes results that are "transient" for a frame (or in
/// other words, is exclusively an output). For example, while "crouching" is
/// technically a result of movement, it is also used as input in the next
/// frame.
#[derive(Component, Reflect, PartialEq, Debug, Default)]
#[cfg_attr(feature = "serialize", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serialize", reflect(Serialize, Deserialize))]
#[reflect(Component)]
pub struct CharacterControllerOutput {
    /// Details about an in-progress crane.
    ///
    /// This is [`None`] if a crane was not active during the current update.
    pub crane: Option<CraneOutput>,
    /// Details about an in progress mantle.
    ///
    /// This is [`None`] if a mantle is not in progress.
    pub mantle: Option<MantleOutput>,
    /// The ledge traversal available if traversal input were pressed.
    pub traversal_candidate: Option<TraversalCandidate>,
    /// The entities this character is touching.
    pub touching_entities: Vec<TouchingEntity>,
}

/// Properties computed while craning.
#[derive(Clone, Copy, Debug, PartialEq, Reflect)]
#[cfg_attr(feature = "serialize", derive(serde::Serialize, serde::Deserialize))]
pub struct CraneOutput {
    /// The body contact supporting the traversal.
    pub support: CraneSupport,
    /// The movement phase active during the current update.
    pub phase: CranePhase,
    /// The selected ledge contact in world space.
    pub ledge_position: Vec3,
    /// The selected ledge wall's outward normal in world space.
    pub wall_normal: Dir3,
}

/// Properties computing while mantling.
///
/// These are properties about the mantle that are transient and are not needed
/// for future updates.
#[derive(Clone, Reflect, PartialEq, Debug)]
#[cfg_attr(feature = "serialize", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serialize", reflect(Serialize, Deserialize))]
pub struct MantleOutput {
    /// The normal of the wall being mantled.
    pub wall_normal: Dir3,
    /// The position of the ledge on the wall.
    pub ledge_position: Vec3,
    /// The collider that supplied the top ledge contact.
    pub ledge_entity: Entity,
}

/// Data related to a hit during [`MoveAndSlide::move_and_slide`].
#[derive(Clone, Reflect, PartialEq, Debug)]
#[cfg_attr(feature = "serialize", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serialize", reflect(Serialize, Deserialize))]
pub struct TouchingEntity {
    /// The entity of the collider that was hit by the shape.
    pub entity: Entity,

    /// The maximum distance that is safe to move in the given direction so that
    /// the collider still keeps a distance of `skin_width` to the other
    /// colliders.
    ///
    /// This is `0.0` when any of the following is true:
    ///
    /// - The collider started off intersecting another collider.
    /// - The collider is moving toward another collider that is already closer
    ///   than `skin_width`.
    ///
    /// If you want to know the real distance to the next collision, use
    /// [`Self::collision_distance`].
    pub distance: f32,

    /// The hit point on the shape that was hit, expressed in world space.
    pub point: Vec3,

    /// The outward surface normal on the hit shape at `point`, expressed in
    /// world space.
    pub normal: Dir3,

    /// The position of the collider at the time of the move and slide
    /// iteration.
    pub character_position: Vec3,

    /// The velocity of the collider at the time of the move and slide
    /// iteration.
    pub character_velocity: Vec3,

    /// The raw distance to the next collision, not respecting skin width.
    /// To move the shape, use [`Self::distance`] instead.
    #[doc(alias = "time_of_impact")]
    pub collision_distance: f32,
}
impl From<MoveAndSlideHitData<'_>> for TouchingEntity {
    fn from(value: MoveAndSlideHitData<'_>) -> Self {
        Self {
            entity: value.entity,
            distance: value.distance,
            point: value.point,
            normal: *value.normal,
            character_position: *value.position,
            character_velocity: *value.velocity,
            collision_distance: value.collision_distance,
        }
    }
}
