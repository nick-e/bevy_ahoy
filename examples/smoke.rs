//! Phase 1a smoke test: does the vendored KCC actually run physics in our
//! workspace? Spawns a floor + a `CharacterController` above it, logs its
//! position/grounded state, and exits — no input, no networking. Pass = the
//! character falls and settles grounded on the floor.
//!
//! Run: `cargo run -p bevy_ahoy --example smoke` (needs a display).

use avian3d::prelude::*;
use bevy::prelude::*;
use bevy_ahoy::prelude::*;
use bevy_enhanced_input::prelude::*;

fn main() -> AppExit {
    App::new()
        .add_plugins((
            DefaultPlugins,
            PhysicsPlugins::default(),
            EnhancedInputPlugin,
            AhoyPlugins::default(),
        ))
        .add_input_context::<PlayerInput>()
        .insert_resource(Probe(Timer::from_seconds(0.4, TimerMode::Repeating), 0.0))
        .add_systems(Startup, setup)
        .add_systems(Update, (probe, quit_after_5s))
        .run()
}

#[derive(Resource)]
struct Probe(Timer, f32);

#[derive(Component, Default)]
struct PlayerInput;

fn setup(mut commands: Commands) {
    // Static floor at y = 0 (top face at y = 0.5).
    commands.spawn((
        RigidBody::Static,
        Collider::cuboid(40.0, 1.0, 40.0),
        Name::new("floor"),
    ));

    // Character dropped from y = 20 onto the floor.
    commands.spawn((
        CharacterController::default(),
        Collider::cylinder(0.7, 1.8),
        Transform::from_xyz(0.0, 20.0, 0.0),
        Name::new("player"),
        PlayerInput,
        actions!(
            PlayerInput[(
                Action::<Movement>::new(),
                DeadZone::default(),
                Bindings::spawn(Cardinal::wasd_keys()),
            )]
        ),
    ));

    commands.spawn((
        Camera3d::default(),
        Transform::from_xyz(0.0, 10.0, 30.0).looking_at(Vec3::Y * 5.0, Vec3::Y),
    ));
}

fn probe(
    time: Res<Time>,
    mut probe: ResMut<Probe>,
    player: Query<(&Transform, &CharacterControllerState), With<CharacterController>>,
) {
    if !probe.0.tick(time.delta()).just_finished() {
        return;
    }
    probe.1 += 0.4;
    for (t, state) in &player {
        info!(
            "t={:.1}s  y={:.3}  grounded={}",
            probe.1,
            t.translation.y,
            state.grounded.is_some()
        );
    }
}

fn quit_after_5s(time: Res<Time>, mut exit: MessageWriter<AppExit>) {
    if time.elapsed_secs() > 5.0 {
        exit.write(AppExit::Success);
    }
}
