//! Two wheelsets on a rigid frame: a bogie, or the whole running gear of a two-axle car.
//!
//! Every offset and yaw is against the track's tangent where the thing is. Curvature is
//! taken as even over the wheelbase for where the frame's ends lie against the track.

use crate::contact::Rail;
use crate::linear::solve;
use crate::track::Route;
use crate::wheelset::{Input, Params};

#[derive(Debug, Clone, Copy)]
pub struct Bogie {
    /// Both wheelsets alike. `moved_mass` and the suspensions here are per bogie and per
    /// wheelset: `lateral` and `yaw` join a wheelset to the frame.
    pub wheelset: Params,
    pub wheelbase: f64,
    /// Mass that sways with the frame: the frame and its share of the body (kg).
    pub frame_mass: f64,
    /// The frame's inertia in yaw (kg m^2).
    pub frame_inertia: f64,
}

/// One wheelset's motion against the track.
#[derive(Debug, Clone, Copy, Default)]
pub struct Axle {
    pub omega: f64,
    pub y: f64,
    pub vy: f64,
    pub yaw: f64,
    pub yaw_rate: f64,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct State {
    /// The frame's centre along the track (m) and the speed (m/s).
    pub s: f64,
    pub v: f64,
    /// Leading, trailing.
    pub axles: [Axle; 2],
    pub y: f64,
    pub vy: f64,
    pub yaw: f64,
    pub yaw_rate: f64,
}

// unknowns: v, then (omega, vy, yaw_rate) of each axle, then the frame's (vy, yaw_rate)
const N: usize = 9;
const V: usize = 0;
const FRAME_Y: usize = 7;
const FRAME_YAW: usize = 8;

/// A spring and damper over the deflection `q`, whose rate is `c · velocities`; implicit.
fn spring(a: &mut [[f64; N + 1]; N], c: &[(usize, f64)], q: f64, k: f64, d: f64, dt: f64) {
    for &(i, ci) in c {
        a[i][N] -= ci * k * q;
        for &(j, cj) in c {
            a[i][j] += ci * cj * (d + k * dt);
        }
    }
}

impl State {
    pub fn rolling(v: f64, b: &Bogie) -> Self {
        let axle = Axle {
            omega: v / b.wheelset.radius,
            ..Axle::default()
        };
        Self {
            v,
            axles: [axle; 2],
            ..Self::default()
        }
    }

    /// Force of the rail on each wheelset's flange (N), positive to the left.
    pub fn flange_forces(&self, b: &Bogie) -> [f64; 2] {
        let p = &b.wheelset;
        self.axles
            .map(|w| -p.flange_stiffness * (w.y.abs() - p.clearance).max(0.0) * w.y.signum())
    }

    pub fn step(&mut self, b: &Bogie, rail: &Rail, route: &Route, input: [Input; 2], dt: f64) {
        let p = &b.wheelset;
        let half = b.wheelbase / 2.0;
        let curve = |s: f64| {
            (
                route.curvature(s),
                (route.curvature(s + self.v * dt) - route.curvature(s)) / dt,
            )
        };
        let mut a = [[0.0; N + 1]; N];
        let mut inertia = |i: usize, m: f64, old: f64| {
            a[i][i] += m / dt;
            a[i][N] += m / dt * old;
        };
        inertia(V, p.moved_mass, self.v);
        for (n, w) in self.axles.iter().enumerate() {
            inertia(1 + 3 * n, p.spin_inertia, w.omega);
            inertia(2 + 3 * n, p.mass, w.vy);
            inertia(3 + 3 * n, p.yaw_inertia, w.yaw_rate);
        }
        inertia(FRAME_Y, b.frame_mass, self.vy);
        inertia(FRAME_YAW, b.frame_inertia, self.yaw_rate);

        let (k_mid, dk_mid) = curve(self.s);
        a[FRAME_Y][N] -= b.frame_mass * self.v * self.v * k_mid;
        a[FRAME_YAW][N] -= b.frame_inertia * self.v * dk_mid;

        for (n, w) in self.axles.iter().enumerate() {
            let x = if n == 0 { half } else { -half };
            let (om, vy, yr) = (1 + 3 * n, 2 + 3 * n, 3 + 3 * n);
            let (k, dk) = curve(self.s + x);
            a[vy][N] -= p.mass * self.v * self.v * k;
            a[yr][N] -= p.yaw_inertia * self.v * dk;

            let speed = self.v.abs().max((w.omega * p.radius).abs()).max(0.1);
            for side in [1.0, -1.0] {
                let r = p.radius + side * p.conicity * w.y.clamp(-p.clearance, p.clearance);
                let cx = [
                    (V, -(1.0 - side * p.half_base * k)),
                    (om, r),
                    (yr, side * p.half_base),
                ];
                let cy = [(V, -w.yaw), (vy, 1.0)];
                let sx = (w.omega * r - self.v * (1.0 - side * p.half_base * k)
                    + side * p.half_base * w.yaw_rate)
                    / speed;
                let sy = (w.vy - self.v * w.yaw) / speed;
                let load = p.axle_load / 2.0;
                let (gx, gy) = rail.slopes(sx, sy, load, p.patch, speed);
                let fx_on = [(V, 1.0), (om, -r), (yr, -side * p.half_base)];
                for (i, f) in fx_on {
                    for (j, c) in cx {
                        a[i][j] -= f * gx * c / speed;
                    }
                }
                // (a yawed wheel's side force holds the car back: the curve's resistance)
                for (i, f) in cy {
                    for (j, c) in cy {
                        a[i][j] += f * gy * c / speed;
                    }
                }
            }

            // primary suspension, to the frame's point beside this wheelset
            let q = w.y - (self.y + self.yaw * x - k_mid * half * half / 2.0);
            let c = [(vy, 1.0), (FRAME_Y, -1.0), (FRAME_YAW, -x)];
            spring(&mut a, &c, q, p.lateral.0, p.lateral.1, dt);
            let q = w.yaw - (self.yaw - k_mid * x);
            let c = [(yr, 1.0), (FRAME_YAW, -1.0)];
            spring(&mut a, &c, q, p.yaw.0, p.yaw.1, dt);
            let beyond = w.y.abs() - p.clearance;
            if beyond > 0.0 {
                let q = beyond * w.y.signum();
                spring(
                    &mut a,
                    &[(vy, 1.0)],
                    q,
                    p.flange_stiffness,
                    p.flange_damping,
                    dt,
                );
            }

            let turning = if w.omega != 0.0 {
                w.omega.signum()
            } else {
                0.0
            };
            a[om][N] += input[n].drive - input[n].brake * turning;
        }

        let mut x = solve(a);
        // a brake can stop its wheels, never turn them back
        let mut locked = false;
        for (n, w) in self.axles.iter().enumerate() {
            let om = 1 + 3 * n;
            let t = input[n];
            if t.brake > 0.0 && x[om] * w.omega <= 0.0 && t.drive.abs() <= t.brake {
                a[om] = [0.0; N + 1];
                a[om][om] = 1.0;
                locked = true;
            }
        }
        if locked {
            x = solve(a);
        }

        self.v = x[V];
        self.s += self.v * dt;
        for (n, w) in self.axles.iter_mut().enumerate() {
            [w.omega, w.vy, w.yaw_rate] = [x[1 + 3 * n], x[2 + 3 * n], x[3 + 3 * n]];
            w.y += w.vy * dt;
            w.yaw += w.yaw_rate * dt;
        }
        self.vy = x[FRAME_Y];
        self.yaw_rate = x[FRAME_YAW];
        self.y += self.vy * dt;
        self.yaw += self.yaw_rate * dt;
    }
}
