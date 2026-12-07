//! Go-to-goal controller for the TurtleBot3. It knows nothing about Python or MuJoCo.
//!
//! At every update it picks the clear direction closest to the goal, then turns
//! towards it while driving. It has no map or memory, so it can get stuck.

use std::f64::consts::{PI, TAU};

/// Top speed, m/s. This is the real Burger's limit.
const MAX_LINEAR: f64 = 0.22;
/// Top turn rate, rad/s.
const MAX_ANGULAR: f64 = 1.5;
/// Forward speed per metre left to the goal, so that the robot slows down near it.
const LINEAR_GAIN: f64 = 1.0;
/// Turn rate per radian of heading error.
const ANGULAR_GAIN: f64 = 2.0;
/// The goal is reached when the robot is this close, m.
const GOAL_TOLERANCE: f64 = 0.05;

/// Space to keep on each side of the robot's centre, m. Its radius is about 0.11.
const CLEARANCE: f64 = 0.18;
/// How far ahead to look for obstacles, m.
const LOOKAHEAD: f64 = 0.7;
/// Don't drive forward with an obstacle this close in front, m.
const STOP_DISTANCE: f64 = 0.17;
/// Distance to assume when the lidar says "too close", m.
const TOO_CLOSE: f64 = 0.12;
/// How much to prefer directions that need less turning. This keeps the robot from
/// switching sides in front of an obstacle.
const TURN_COST: f64 = 0.3;

/// Where the robot is, in world coordinates.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pose {
    /// Metres.
    pub x: f64,
    /// Metres.
    pub y: f64,
    /// Radians, counterclockwise from the world's x axis, between -pi and pi.
    pub heading: f64,
}

/// The speeds the robot should move at.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Command {
    /// Metres per second, positive is forward.
    pub linear: f64,
    /// Radians per second, positive is counterclockwise (left).
    pub angular: f64,
}

impl Command {
    pub const STOP: Self = Self {
        linear: 0.0,
        angular: 0.0,
    };
}

/// Drives the robot to a goal point, around obstacles that the lidar sees.
#[derive(Debug)]
pub struct Controller {
    /// Goal position (x, y) in world coordinates, metres.
    pub goal: (f64, f64),
}

impl Controller {
    pub fn new(goal: (f64, f64)) -> Self {
        Self { goal }
    }

    /// Compute the next command.
    ///
    /// `scan` is the latest lidar scan in metres, evenly spaced counterclockwise from
    /// straight ahead. Infinity means nothing in range, and -infinity means too close.
    pub fn update(&mut self, pose: Pose, scan: &[f64]) -> Command {
        let (dx, dy) = (self.goal.0 - pose.x, self.goal.1 - pose.y);
        let distance = dx.hypot(dy);
        if distance < GOAL_TOLERANCE {
            return Command::STOP;
        }

        // Directions from here on are relative to the robot: 0 is straight ahead.
        let goal_direction = wrap_angle(dy.atan2(dx) - pose.heading);
        let obstacles = obstacles(scan);

        // Obstacles behind the goal don't matter.
        let lookahead = distance.min(LOOKAHEAD);
        let Some(direction) = clear_direction(goal_direction, &obstacles, lookahead) else {
            return Command::STOP;
        };

        // Slow down near the goal and in turns, and turn on the spot if it is behind.
        let linear = if is_clear(0.0, &obstacles, STOP_DISTANCE) {
            (LINEAR_GAIN * distance).min(MAX_LINEAR) * direction.cos().max(0.0)
        } else {
            0.0
        };
        let angular = (ANGULAR_GAIN * direction).clamp(-MAX_ANGULAR, MAX_ANGULAR);
        Command { linear, angular }
    }
}

/// Wrap an angle to between -pi and pi.
fn wrap_angle(angle: f64) -> f64 {
    (angle + PI).rem_euclid(TAU) - PI
}

/// Convert a scan to (angle, distance) pairs, leaving out rays that hit nothing.
fn obstacles(scan: &[f64]) -> Vec<(f64, f64)> {
    let step = TAU / scan.len() as f64;
    scan.iter()
        .enumerate()
        .filter(|(_, range)| **range < f64::INFINITY)
        .map(|(i, range)| (i as f64 * step, range.max(TOO_CLOSE)))
        .collect()
}

/// Check that the robot can drive `length` metres in a direction without hitting anything.
fn is_clear(direction: f64, obstacles: &[(f64, f64)], length: f64) -> bool {
    obstacles.iter().all(|&(angle, distance)| {
        let (sin, cos) = (angle - direction).sin_cos();
        let (ahead, sideways) = (distance * cos, distance * sin);
        ahead <= 0.0 || ahead > length || sideways.abs() > CLEARANCE
    })
}

/// Find the best clear direction: close to the goal's, without turning too much.
fn clear_direction(goal: f64, obstacles: &[(f64, f64)], lookahead: f64) -> Option<f64> {
    if is_clear(goal, obstacles, lookahead) {
        return Some(goal);
    }
    let cost = |direction: f64| wrap_angle(direction - goal).abs() + TURN_COST * direction.abs();
    (-180..180)
        .step_by(3)
        .map(|degrees| f64::from(degrees).to_radians())
        .filter(|&direction| is_clear(direction, obstacles, lookahead))
        .min_by(|&a, &b| cost(a).total_cmp(&cost(b)))
}

#[cfg(test)]
mod tests {
    use super::*;

    const START: Pose = Pose {
        x: 0.0,
        y: 0.0,
        heading: 0.0,
    };
    const NOTHING: [f64; 360] = [f64::INFINITY; 360];

    fn update(goal: (f64, f64), pose: Pose, scan: &[f64]) -> Command {
        Controller::new(goal).update(pose, scan)
    }

    #[test]
    fn stops_at_the_goal() {
        assert_eq!(update((0.0, 0.0), START, &NOTHING), Command::STOP);
    }

    #[test]
    fn drives_straight_to_a_goal_ahead() {
        let command = update((1.0, 0.0), START, &NOTHING);
        assert!(command.linear > 0.0);
        assert!(command.angular.abs() < 1e-9);
    }

    #[test]
    fn turns_towards_the_goal() {
        assert!(update((1.0, 1.0), START, &NOTHING).angular > 0.0);
        assert!(update((1.0, -1.0), START, &NOTHING).angular < 0.0);
    }

    #[test]
    fn turns_on_the_spot_when_the_goal_is_behind() {
        let command = update((-1.0, 0.1), START, &NOTHING);
        assert_eq!(command.linear, 0.0);
        assert!(command.angular > 0.0);
    }

    #[test]
    fn turns_the_short_way_round() {
        // Facing just left of backwards, with the goal just right of backwards.
        let pose = Pose {
            heading: 3.0,
            ..START
        };
        assert!(update((-1.0, -0.1), pose, &NOTHING).angular > 0.0);
    }

    #[test]
    fn steers_around_an_obstacle() {
        // Something 0.5 m ahead, mostly on the left: pass it on the right.
        let mut scan = NOTHING;
        scan[..20].fill(0.5);
        let command = update((2.0, 0.0), START, &scan);
        assert!(command.linear > 0.0);
        assert!(command.angular < 0.0);
    }

    #[test]
    fn ignores_obstacles_behind_the_goal() {
        let mut scan = NOTHING;
        scan[0] = 0.5;
        let command = update((0.3, 0.0), START, &scan);
        assert!(command.linear > 0.0);
        assert!(command.angular.abs() < 1e-9);
    }

    #[test]
    fn does_not_drive_into_something_too_close() {
        let mut scan = NOTHING;
        scan[0] = f64::NEG_INFINITY;
        assert_eq!(update((1.0, 0.0), START, &scan).linear, 0.0);
    }

    #[test]
    fn stops_when_surrounded() {
        assert_eq!(update((1.0, 0.0), START, &[0.15; 360]), Command::STOP);
    }
}
