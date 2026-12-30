//! Rheostatic drives: the two series motors of a bogie in series across the line, with a
//! drum or group controller that a pilot motor turns step by step for as long as the current
//! stays under what the pedal asks for.
//!
//! From sources: Tatra T3 has 75 starting and 100 braking steps (powerwiki.cz). KTM-5M3 has
//! 4 x 45 kW DK-259, 550 V, gear 7.143, and an EKG-33B controller with 12 rheostat
//! positions, 2 without and 3 of field weakening (eltroll2.ru).
//! Everything else is assumed until there are real diagrams: resistances, the
//! magnetisation curve, pedal currents, pilot speed, the T3's gear and field steps, and the
//! KTM's braking steps. The DK-259's parallel field winding is not modelled.

use crate::wheelset::Input;

/// Armature and field resistance of one motor (ohm).
const MOTOR_R: f64 = 0.12;
/// Flux constant of a saturated motor (V s/rad) and the current of half saturation (A).
const FLUX: f64 = 2.156;
const HALF: f64 = 60.0;
/// The lag of the motor current (s).
const LAG: f64 = 0.05;

/// One car's electrics.
#[derive(Debug, Clone, Copy)]
pub struct Spec {
    pub line: f64,
    pub gear: f64,
    /// The whole starting rheostat (ohm).
    pub rheostat: f64,
    /// Steps over which the rheostat is cut out, then steps left without it, then steps of
    /// field weakening down to `weakest` of the flux.
    pub start_steps: u32,
    pub plain_steps: u32,
    pub weak_steps: u32,
    pub weakest: f64,
    pub brake_steps: u32,
    /// Controller steps per second.
    pub pilot: f64,
    /// For each pedal notch: the current held (A) and the step the controller stops at.
    pub power: [(f64, u32); 5],
    pub brake: [f64; 5],
}

/// Tatra T3: a fine-stepped drum accelerator.
pub const TATRA_T3: Spec = Spec {
    line: 600.0,
    gear: 7.36,
    rheostat: 9.76,
    start_steps: 75,
    plain_steps: 0,
    weak_steps: 24,
    weakest: 0.46,
    brake_steps: 100,
    pilot: 30.0,
    power: [
        (70.0, 99),
        (105.0, 99),
        (140.0, 99),
        (170.0, 99),
        (190.0, 99),
    ],
    brake: [70.0, 105.0, 140.0, 170.0, 190.0],
};

/// KTM-5M3 (71-605): coarse positions, so the current and the pull come in jolts. The
/// first notch is the single manoeuvring position, the next ones run on further.
pub const KTM_5M3: Spec = Spec {
    line: 550.0,
    gear: 7.143,
    rheostat: 7.0,
    start_steps: 12,
    plain_steps: 2,
    weak_steps: 3,
    weakest: 0.5,
    brake_steps: 17,
    pilot: 8.0,
    power: [
        (80.0, 1),
        (150.0, 13),
        (170.0, 14),
        (180.0, 17),
        (200.0, 17),
    ],
    brake: [60.0, 110.0, 150.0, 180.0, 200.0],
};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Pedal {
    #[default]
    Coast,
    /// Notch 1 to 5.
    Power(u8),
    Brake(u8),
}

#[derive(Debug, Clone, Copy)]
pub struct Drive {
    pub spec: Spec,
    /// Steps the drum has made in the present mode.
    pub position: u32,
    /// Motor current (A).
    pub current: f64,
    clock: f64,
    braking: bool,
}

fn flux(current: f64) -> f64 {
    FLUX * current / (current + HALF)
}

impl Drive {
    pub fn new(spec: Spec) -> Self {
        Self {
            spec,
            position: 0,
            current: 0.0,
            clock: 0.0,
            braking: false,
        }
    }

    fn weakening(&self) -> f64 {
        let c = &self.spec;
        if self.braking {
            return 1.0;
        }
        let steps = self
            .position
            .saturating_sub(c.start_steps + c.plain_steps)
            .min(c.weak_steps);
        1.0 - (1.0 - c.weakest) * f64::from(steps) / f64::from(c.weak_steps)
    }

    /// Rheostat left in circuit at the present step (ohm).
    fn resistance(&self) -> f64 {
        let c = &self.spec;
        let steps = if self.braking {
            c.brake_steps
        } else {
            c.start_steps
        };
        let left = 1.0 - f64::from(self.position.min(steps)) / f64::from(steps);
        c.rheostat * left * left
    }

    /// Current the circuit would settle at, for the two motors turning at `motors` rad/s
    /// together.
    fn settled(&self, motors: f64) -> f64 {
        let r = self.resistance() + 2.0 * MOTOR_R;
        let line = if self.braking { 0.0 } else { self.spec.line };
        let sign = if self.braking { 1.0 } else { -1.0 };
        // the flux depends on the current itself: find where the circuit balances
        let (mut lo, mut hi) = (0.0, 2_000.0);
        for _ in 0..40 {
            let i = (lo + hi) / 2.0;
            let emf = flux(i) * self.weakening() * motors.abs();
            if line + sign * emf - i * r > 0.0 {
                lo = i;
            } else {
                hi = i;
            }
        }
        lo
    }

    /// Advance by `dt` with the axles of the bogie at `omega` (rad/s); the torques to put on
    /// them.
    pub fn step(&mut self, pedal: Pedal, omega: [f64; 2], dt: f64) -> [Input; 2] {
        let c = self.spec;
        let motors = (omega[0] + omega[1]) * c.gear;
        let notch = |n: u8| usize::from(n.clamp(1, 5)) - 1;
        let braking = matches!(pedal, Pedal::Brake(_));
        if braking != self.braking {
            self.braking = braking;
            self.position = 0;
            self.current = 0.0;
            if braking {
                // the drum has followed the speed while coasting
                while self.position < c.brake_steps && self.settled(motors) < c.brake[0] {
                    self.position += 1;
                }
            }
        }
        let (limit, last) = match pedal {
            Pedal::Coast => {
                self.position = 0;
                self.current = 0.0;
                return [Input::default(); 2];
            }
            Pedal::Power(n) => c.power[notch(n)],
            Pedal::Brake(n) => (c.brake[notch(n)], c.brake_steps),
        };
        // the current relay runs the pilot motor or stops it
        self.clock += c.pilot * dt;
        while self.clock >= 1.0 {
            self.clock -= 1.0;
            if self.current < limit && self.position < last {
                self.position += 1;
            }
        }
        let settled = self.settled(motors);
        self.current += (settled - self.current) * (dt / LAG).min(1.0);
        let torque = c.gear * flux(self.current) * self.weakening() * self.current;
        let input = if braking {
            Input {
                drive: 0.0,
                brake: torque,
            }
        } else {
            Input {
                drive: torque,
                brake: 0.0,
            }
        };
        [input; 2]
    }
}
