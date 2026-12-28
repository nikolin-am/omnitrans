//! One rigid wheelset with coned wheels on the track.
//!
//! The velocities are stepped implicitly, with the creep forces as secant slopes: at a
//! crawl they are far too stiff for an explicit step of a millisecond.

use crate::contact::Rail;
use crate::track::Route;

/// Below this reference speed (m/s) creepage is not divided by the speed itself.
const CRAWL: f64 = 0.1;

#[derive(Debug, Clone, Copy)]
pub struct Params {
    /// Mass of the wheelset (kg) and the whole mass it has to move (kg).
    pub mass: f64,
    pub moved_mass: f64,
    /// Inertia in yaw and about the axle (kg m^2).
    pub yaw_inertia: f64,
    pub spin_inertia: f64,
    /// Nominal rolling radius (m), tread conicity, half distance between contacts (m).
    pub radius: f64,
    pub conicity: f64,
    pub half_base: f64,
    /// Free play before the flange touches (m), its stiffness (N/m) and damping.
    pub clearance: f64,
    pub flange_stiffness: f64,
    pub flange_damping: f64,
    /// Vertical load on the axle (N) and contact half-axis (m).
    pub axle_load: f64,
    pub patch: f64,
    /// Primary suspension to a frame that follows the track exactly (a stand-in until
    /// there is a bogie): lateral (N/m, N s/m) and yaw (N m/rad, N m s/rad).
    pub lateral: (f64, f64),
    pub yaw: (f64, f64),
}

impl Default for Params {
    /// Round figures of the order of a tram's axle, standard gauge. Not a real vehicle's.
    fn default() -> Self {
        Self {
            mass: 900.0,
            moved_mass: 5_000.0,
            yaw_inertia: 500.0,
            spin_inertia: 60.0,
            radius: 0.35,
            conicity: 0.1,
            half_base: 0.75,
            clearance: 0.006,
            flange_stiffness: 2.0e7,
            flange_damping: 5.0e4,
            axle_load: 50_000.0,
            patch: 0.006,
            lateral: (4.0e6, 2.0e4),
            yaw: (4.0e6, 2.0e4),
        }
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub struct State {
    /// Distance along the track (m) and speed (m/s).
    pub s: f64,
    pub v: f64,
    /// Wheel rotation (rad/s).
    pub omega: f64,
    /// Offset from the centreline (m) and its rate.
    pub y: f64,
    pub vy: f64,
    /// Yaw against the track's tangent (rad) and its rate.
    pub yaw: f64,
    pub yaw_rate: f64,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct Input {
    /// Motor torque on the axle (N m), and brake torque against the rotation (N m, >= 0).
    pub drive: f64,
    pub brake: f64,
}

/// Solve a 4x4 system by elimination with partial pivoting.
fn solve(mut a: [[f64; 5]; 4]) -> [f64; 4] {
    for col in 0..4 {
        let pivot = (col..4)
            .max_by(|&i, &j| a[i][col].abs().total_cmp(&a[j][col].abs()))
            .unwrap_or(col);
        a.swap(col, pivot);
        let top = a[col];
        for row in a.iter_mut().skip(col + 1) {
            let f = row[col] / top[col];
            for (x, t) in row.iter_mut().zip(top).skip(col) {
                *x -= f * t;
            }
        }
    }
    let mut x = [0.0; 4];
    for i in (0..4).rev() {
        let rest: f64 = (i + 1..4).map(|j| a[i][j] * x[j]).sum();
        x[i] = (a[i][4] - rest) / a[i][i];
    }
    x
}

impl State {
    /// Rolling without slip at `v`.
    pub fn rolling(v: f64, p: &Params) -> Self {
        Self {
            v,
            omega: v / p.radius,
            ..Self::default()
        }
    }

    pub fn step(&mut self, p: &Params, rail: &Rail, route: &Route, input: Input, dt: f64) {
        let k = route.curvature(self.s);
        let dk = (route.curvature(self.s + self.v * dt) - k) / dt;
        let speed = self.v.abs().max((self.omega * p.radius).abs()).max(CRAWL);
        let flange = self.y.abs() - p.clearance;
        let (fk, fc) = if flange > 0.0 {
            (p.flange_stiffness, p.flange_damping)
        } else {
            (0.0, 0.0)
        };
        let flange_force = -fk * flange.max(0.0) * self.y.signum();

        // unknowns: v, omega, vy, yaw_rate (the columns), and the right-hand side
        let mut a = [[0.0; 5]; 4];
        let inertia = [p.moved_mass, p.spin_inertia, p.mass, p.yaw_inertia];
        let old = [self.v, self.omega, self.vy, self.yaw_rate];
        for i in 0..4 {
            a[i][i] = inertia[i] / dt;
            a[i][4] = inertia[i] / dt * old[i];
        }
        for side in [1.0, -1.0] {
            let r = p.radius + side * p.conicity * self.y.clamp(-p.clearance, p.clearance);
            // creepage times `speed`, as coefficients of the unknowns
            let cx = [-(1.0 - side * p.half_base * k), r, 0.0, side * p.half_base];
            let cy = [-self.yaw, 0.0, 1.0, 0.0];
            let value = |c: [f64; 4]| (0..4).map(|i| c[i] * old[i]).sum::<f64>() / speed;
            let (gx, gy) = rail.slopes(value(cx), value(cy), p.axle_load / 2.0, p.patch, speed);
            // longitudinal force = +gx * sx: forward on the body, against the wheel's turn
            let fx_on = [1.0, -r, 0.0, -side * p.half_base];
            // lateral force = -gy * sy
            let fy_on = [0.0, 0.0, -1.0, 0.0];
            for i in 0..4 {
                for j in 0..4 {
                    a[i][j] -= fx_on[i] * gx * cx[j] / speed;
                    a[i][j] -= fy_on[i] * gy * cy[j] / speed;
                }
            }
        }
        // suspension and flange, implicit in the rates
        let (ky, cy) = p.lateral;
        a[2][2] += cy + fc + (ky + fk) * dt;
        a[2][4] += -ky * self.y + flange_force - p.mass * self.v * self.v * k;
        let (kt, ct) = p.yaw;
        a[3][3] += ct + kt * dt;
        a[3][4] += -kt * self.yaw - p.yaw_inertia * self.v * dk;
        // drive, and the brake against the way the wheels turn
        let turning = if self.omega != 0.0 {
            self.omega.signum()
        } else {
            0.0
        };
        a[1][4] += input.drive - input.brake * turning;

        let mut x = solve(a);
        // the brake can stop the wheels, never turn them back
        if input.brake > 0.0 && (x[1] * self.omega <= 0.0) && input.drive.abs() <= input.brake {
            a[1] = [0.0, 1.0, 0.0, 0.0, 0.0];
            x = solve(a);
        }
        [self.v, self.omega, self.vy, self.yaw_rate] = x;
        self.s += self.v * dt;
        self.y += self.vy * dt;
        self.yaw += self.yaw_rate * dt;
    }
}
