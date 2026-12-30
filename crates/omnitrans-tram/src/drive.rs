//! The drum-accelerator drive of the PCC family (Tatra T3, Konstal 105N): the two series
//! motors of a bogie in series across the line, with a rheostat that a pilot motor cuts out
//! step by step for as long as the current stays under what the pedal asks for.
//!
//! From sources: 4 x 41.5 kW LTa 220 (300 V, 150 A), gear 7.17 (transportszynowy.pl);
//! 75 starting and 100 braking steps (powerwiki.cz, for the T3's TR 37).
//! Everything else here is assumed until there are real diagrams: resistances, the
//! magnetisation curve, motor speed at rating, pedal currents, pilot speed, field steps.

use crate::wheelset::Input;

const LINE: f64 = 600.0;
const GEAR: f64 = 7.17;
/// Armature and field resistance of one motor (ohm).
const MOTOR_R: f64 = 0.12;
/// Flux constant of a saturated motor (V s/rad) and the current of half saturation (A):
/// 282 V of back EMF at 150 A and 1750 rpm.
const FLUX: f64 = 2.156;
const HALF: f64 = 60.0;
/// The whole starting rheostat (ohm).
const RHEOSTAT: f64 = 9.76;
const START_STEPS: u32 = 75;
const BRAKE_STEPS: u32 = 100;
/// Field weakening after the rheostat is out: this many small steps down to this much flux.
const WEAK_STEPS: u32 = 24;
const WEAKEST: f64 = 0.46;
/// Pilot motor speed (steps/s) and the lag of the motor current (s).
const PILOT: f64 = 30.0;
const LAG: f64 = 0.05;
/// Current held at each pedal notch (A).
const NOTCHES: [f64; 5] = [70.0, 105.0, 140.0, 170.0, 190.0];

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Pedal {
    #[default]
    Coast,
    /// Notch 1 to 5.
    Power(u8),
    Brake(u8),
}

#[derive(Debug, Clone, Copy, Default)]
pub struct Drive {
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

/// Rheostat left in circuit after `position` of `steps` (ohm).
fn resistance(position: u32, steps: u32) -> f64 {
    let left = 1.0 - f64::from(position.min(steps)) / f64::from(steps);
    RHEOSTAT * left * left
}

impl Drive {
    fn weakening(&self) -> f64 {
        if self.braking {
            return 1.0;
        }
        let steps = self.position.saturating_sub(START_STEPS).min(WEAK_STEPS);
        1.0 - (1.0 - WEAKEST) * f64::from(steps) / f64::from(WEAK_STEPS)
    }

    /// Current the circuit would settle at, for the two motors turning at `motors` rad/s
    /// together.
    fn settled(&self, motors: f64) -> f64 {
        let steps = if self.braking {
            BRAKE_STEPS
        } else {
            START_STEPS
        };
        let r = resistance(self.position, steps) + 2.0 * MOTOR_R;
        let line = if self.braking { 0.0 } else { LINE };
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
        let motors = (omega[0] + omega[1]) * GEAR;
        let notch = |n: u8| NOTCHES[usize::from(n.clamp(1, 5)) - 1];
        let braking = matches!(pedal, Pedal::Brake(_));
        if braking != self.braking {
            self.braking = braking;
            self.position = 0;
            self.current = 0.0;
            if braking {
                // the drum has followed the speed while coasting
                while self.position < BRAKE_STEPS && self.settled(motors) < NOTCHES[0] {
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
            Pedal::Power(n) => (notch(n), START_STEPS + WEAK_STEPS),
            Pedal::Brake(n) => (notch(n), BRAKE_STEPS),
        };
        // the current relay runs the pilot motor or stops it
        self.clock += PILOT * dt;
        while self.clock >= 1.0 {
            self.clock -= 1.0;
            if self.current < limit && self.position < last {
                self.position += 1;
            }
        }
        let settled = self.settled(motors);
        self.current += (settled - self.current) * (dt / LAG).min(1.0);
        let torque = GEAR * flux(self.current) * self.weakening() * self.current;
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
