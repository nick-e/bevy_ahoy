mod common;

use std::time::Duration;

use approx::abs_diff_eq;
use common::*;
use rstest::rstest;

const CHARACTER_STEP_SIZES: [f32; 4] = [0.3, 0.4, 0.7, 1.0];
const CHARACTER_STEP_HEIGHT_MARGINS: [f32; 2] = [0.1, 0.15];
const CHARACTER_SPEEDS: [f32; 4] = [3.0, 8.0, 12.0, 16.0];
const MIN_STEP_LEDGE_SPACE: f32 = 0.1;
const MOVEMENT_TICKS: usize = 8;
const LOW_SPEED_MOVEMENT_TICKS: usize = 32;
const LOW_SPEED_APPROACH_CLEARANCES: [f32; 7] = [0.20, 0.21, 0.22, 0.23, 0.235, 0.24, 0.25];

#[derive(Clone, Copy, Debug)]
struct StepCase {
    step_size: f32,
    step_height_margin: f32,
    character_speed: f32,
}

const HIGH_SPEED_STEP_CASE: StepCase = StepCase {
    step_size: 0.3,
    step_height_margin: 0.15,
    character_speed: 24.0,
};

#[rstest]
fn character_steps_over_obstacle_below_configured_step_size(
    #[values(
        CHARACTER_STEP_SIZES[0],
        CHARACTER_STEP_SIZES[1],
        CHARACTER_STEP_SIZES[2],
        CHARACTER_STEP_SIZES[3]
    )]
    step_size: f32,
    #[values(
        CHARACTER_STEP_HEIGHT_MARGINS[0],
        CHARACTER_STEP_HEIGHT_MARGINS[1]
    )]
    step_height_margin: f32,
    #[values(
        CHARACTER_SPEEDS[0],
        CHARACTER_SPEEDS[1],
        CHARACTER_SPEEDS[2],
        CHARACTER_SPEEDS[3]
    )]
    character_speed: f32,
) {
    let case = StepCase {
        step_size,
        step_height_margin,
        character_speed,
    };
    let obstacle_height = case.step_size - case.step_height_margin;
    let mut fixture = step_fixture(obstacle_height, case);
    let expected_height = obstacle_height + START_Y;
    let mut end = fixture.position();

    for _ in 0..MOVEMENT_TICKS {
        end = fixture.update(FORWARD);
        if abs_diff_eq!(end.y, expected_height, epsilon = POSITION_EPSILON) {
            break;
        }
    }
    assert!(
        abs_diff_eq!(end.y, expected_height, epsilon = POSITION_EPSILON),
        "{case:?}: expected character height {expected_height:.4}, got {:.4}",
        end.y
    );
}

#[rstest]
fn low_speed_character_lifts_directly_to_step_surface(
    #[values(
        LOW_SPEED_APPROACH_CLEARANCES[0],
        LOW_SPEED_APPROACH_CLEARANCES[1],
        LOW_SPEED_APPROACH_CLEARANCES[2],
        LOW_SPEED_APPROACH_CLEARANCES[3],
        LOW_SPEED_APPROACH_CLEARANCES[4],
        LOW_SPEED_APPROACH_CLEARANCES[5],
        LOW_SPEED_APPROACH_CLEARANCES[6]
    )]
    approach_clearance: f32,
) {
    let case = StepCase {
        step_size: 1.0,
        step_height_margin: 0.1,
        character_speed: 3.0,
    };
    let config = FixtureConfig::new(1.77, 0.3, SKIN_WIDTH, 0.0, 1.0);
    let obstacle_height = case.step_size - case.step_height_margin;
    let mut fixture = CharacterControllerFixture::with_config_and_approach_clearance(
        config,
        obstacle_height,
        approach_clearance,
    );
    {
        let mut controller = fixture.controller_mut();
        controller.acceleration_hz = 8.0;
        controller.min_step_ledge_space = 0.2;
        controller.min_walk_cos = 45.0_f32.to_radians().cos();
        controller.speed = case.character_speed;
        controller.step_size = case.step_size;
    }
    let start = fixture.position();
    let expected_height = start.y + obstacle_height;
    let maximum_horizontal_movement = case.character_speed / TICK_HZ as f32;
    let mut previous = start;
    let mut reached_step_height = false;

    for _ in 0..LOW_SPEED_MOVEMENT_TICKS {
        let position = fixture.update(FORWARD);

        assert!(
            ((position.x - previous.x).powi(2) + (position.z - previous.z).powi(2)).sqrt()
                <= maximum_horizontal_movement + f32::EPSILON,
            "step support probe changed horizontal movement: {previous:?} -> {position:?}"
        );
        assert!(
            abs_diff_eq!(position.y, start.y, epsilon = POSITION_EPSILON)
                || abs_diff_eq!(position.y, expected_height, epsilon = POSITION_EPSILON),
            "character stopped between floor and step heights: {position:?}"
        );
        assert!(
            fixture
                .obstacle_penetration()
                .is_none_or(|penetration| penetration <= 1.0e-4),
            "character penetrated the step at {position:?}"
        );
        reached_step_height |=
            abs_diff_eq!(position.y, expected_height, epsilon = POSITION_EPSILON);
        previous = position;
    }

    assert!(
        reached_step_height,
        "{case:?}, approach clearance {approach_clearance}: character never reached step height {expected_height:.4}"
    );
    assert!(
        abs_diff_eq!(
            fixture.position().y,
            expected_height,
            epsilon = POSITION_EPSILON
        ),
        "character did not finish on the step"
    );
    assert_eq!(
        fixture.state().grounded.map(|hit| hit.entity),
        Some(fixture.obstacle),
        "character did not become grounded on the step"
    );
    for _ in 0..4 {
        let position = fixture.update(Default::default());
        assert!(
            abs_diff_eq!(position.y, expected_height, epsilon = POSITION_EPSILON),
            "character did not remain at step height: {position:?}"
        );
        assert_eq!(
            fixture.state().grounded.map(|hit| hit.entity),
            Some(fixture.obstacle),
            "character did not remain grounded on the step"
        );
    }
}

#[test]
fn jump_clears_step_crossing_grace() {
    let case = StepCase {
        step_size: 1.0,
        step_height_margin: 0.1,
        character_speed: 3.0,
    };
    let config = FixtureConfig::new(1.77, 0.3, SKIN_WIDTH, 0.0, 1.0);
    let obstacle_height = case.step_size - case.step_height_margin;
    let mut fixture = CharacterControllerFixture::with_config(config, obstacle_height);
    {
        let mut controller = fixture.controller_mut();
        controller.acceleration_hz = 8.0;
        controller.min_step_ledge_space = 0.2;
        controller.min_walk_cos = 45.0_f32.to_radians().cos();
        controller.speed = case.character_speed;
        controller.step_size = case.step_size;
    }
    let expected_height = fixture.position().y + obstacle_height;
    let mut reached_step_height = false;

    for _ in 0..LOW_SPEED_MOVEMENT_TICKS {
        let position = fixture.update(FORWARD);
        if abs_diff_eq!(position.y, expected_height, epsilon = POSITION_EPSILON) {
            reached_step_height = true;
            break;
        }
    }
    assert!(reached_step_height, "character never started the step");

    let before_jump = fixture.position();
    fixture.request_jump();
    let after_jump = fixture.update(Default::default());

    assert!(
        after_jump.y > before_jump.y,
        "jump did not raise the character: {before_jump:?} -> {after_jump:?}"
    );
    assert_eq!(fixture.state().step_crossing.elapsed(), Duration::MAX);
}

#[test]
fn high_speed_step_does_not_launch_character() {
    let case = HIGH_SPEED_STEP_CASE;
    let obstacle_height = case.step_size - case.step_height_margin;
    let mut fixture = step_fixture(obstacle_height, case);
    let expected_height = obstacle_height + START_Y;
    let mut maximum_height = fixture.position().y;
    let mut reached_step_height = false;

    for _ in 0..MOVEMENT_TICKS {
        let position = fixture.update(FORWARD);
        maximum_height = maximum_height.max(position.y);
        reached_step_height |=
            abs_diff_eq!(position.y, expected_height, epsilon = POSITION_EPSILON);
    }

    assert!(
        maximum_height <= expected_height + POSITION_EPSILON,
        "{case:?}: step launched character above {expected_height:.4}, reached {maximum_height:.4}"
    );
    assert!(
        reached_step_height,
        "{case:?}: character never reached step height {expected_height:.4}"
    );
}

#[rstest]
fn character_stops_at_obstacle_above_configured_step_size(
    #[values(
        CHARACTER_STEP_SIZES[0],
        CHARACTER_STEP_SIZES[1],
        CHARACTER_STEP_SIZES[2],
        CHARACTER_STEP_SIZES[3]
    )]
    step_size: f32,
    #[values(
        CHARACTER_STEP_HEIGHT_MARGINS[0],
        CHARACTER_STEP_HEIGHT_MARGINS[1]
    )]
    step_height_margin: f32,
    #[values(
        CHARACTER_SPEEDS[0],
        CHARACTER_SPEEDS[1],
        CHARACTER_SPEEDS[2],
        CHARACTER_SPEEDS[3]
    )]
    character_speed: f32,
) {
    let case = StepCase {
        step_size,
        step_height_margin,
        character_speed,
    };
    let obstacle_height = case.step_size + case.step_height_margin;
    let mut fixture = step_fixture(obstacle_height, case);
    let start = fixture.position();

    for _ in 0..MOVEMENT_TICKS {
        fixture.update(FORWARD);
    }

    let end = fixture.position();
    assert!(
        abs_diff_eq!(end.y, start.y, epsilon = POSITION_EPSILON),
        "{case:?}: expected character height {:.4}, got {:.4}",
        start.y,
        end.y
    );
    assert!(
        end.z >= WALL_FRONT_Z + CHARACTER_RADIUS + SKIN_WIDTH - POSITION_EPSILON,
        "{case:?}: character passed through oversized step: {start:?} -> {end:?}"
    );
}

fn step_fixture(obstacle_height: f32, case: StepCase) -> CharacterControllerFixture {
    let mut fixture = CharacterControllerFixture::new(obstacle_height);
    let mut controller = fixture.controller_mut();

    controller.step_size = case.step_size;
    controller.min_step_ledge_space = MIN_STEP_LEDGE_SPACE;
    controller.speed = case.character_speed;
    controller.acceleration_hz = TICK_HZ as f32;
    fixture
}
