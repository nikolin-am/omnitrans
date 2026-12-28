//! Creep force between wheel and rail after O. Polach, "Creep forces in simulations of
//! traction vehicles running on adhesion limit", Wear 258 (2005). Spin creep is not
//! modelled yet.

/// Shear modulus of steel (Pa).
const G: f64 = 8.4e10;
/// Kalker's coefficients for a nearly circular contact patch.
const C11: f64 = 4.12;
const C22: f64 = 3.67;

#[derive(Debug, Clone, Copy)]
pub struct Rail {
    /// Friction at no slip speed.
    pub mu0: f64,
    /// Friction at high slip speed over `mu0`.
    pub a: f64,
    /// How fast friction falls with slip speed (s/m).
    pub b: f64,
    /// Polach's reduction factors in the adhesion and slip areas.
    pub k_adhesion: f64,
    pub k_slip: f64,
}

impl Rail {
    pub const DRY: Rail = Rail {
        mu0: 0.55,
        a: 0.4,
        b: 0.6,
        k_adhesion: 1.0,
        k_slip: 0.4,
    };
    pub const WET: Rail = Rail {
        mu0: 0.3,
        a: 0.4,
        b: 0.2,
        k_adhesion: 0.3,
        k_slip: 0.1,
    };

    /// `(fx, fy)` over `(sx, sy)` as secant slopes (N per unit creepage, never negative):
    /// the force is `slope * creepage`, against the creepage's sense as the caller sets it.
    /// `load` in N, `patch` the contact half-axis (m), `speed` the reference speed (m/s).
    pub fn slopes(&self, sx: f64, sy: f64, load: f64, patch: f64, speed: f64) -> (f64, f64) {
        if load <= 0.0 {
            return (0.0, 0.0);
        }
        let s = sx.hypot(sy);
        let (dx, dy) = if s > 1e-12 {
            (sx / s, sy / s)
        } else {
            (1.0, 0.0)
        };
        let s = s.max(1e-9);
        let mu = self.mu0 * ((1.0 - self.a) * (-self.b * s * speed).exp() + self.a);
        let c = (C11 * dx).hypot(C22 * dy);
        let e = G * std::f64::consts::PI * patch * patch * c * s / (4.0 * load * mu);
        let ka = self.k_adhesion * e;
        let f = 2.0 * load * mu / std::f64::consts::PI
            * (ka / (1.0 + ka * ka) + (self.k_slip * e).atan());
        (f / s, f / s)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn force_stays_within_friction_and_wet_holds_less() {
        let force = |r: Rail, s: f64| r.slopes(s, 0.0, 40_000.0, 0.006, 10.0).0 * s;
        for i in 1..1000 {
            let s = i as f64 * 0.001;
            assert!(force(Rail::DRY, s) <= Rail::DRY.mu0 * 40_000.0);
            assert!(force(Rail::WET, s) < force(Rail::DRY, s));
        }
    }
}
