//! The track centreline as curvature over distance, with switches.

/// A piece of track whose curvature (1/m) goes linearly from `from` to `to`:
/// straight (both 0), arc (equal) or transition curve (clothoid).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Segment {
    pub length: f64,
    pub from: f64,
    pub to: f64,
}

impl Segment {
    pub fn straight(length: f64) -> Self {
        Self {
            length,
            from: 0.0,
            to: 0.0,
        }
    }

    /// `radius` > 0 bends left, < 0 right.
    pub fn arc(length: f64, radius: f64) -> Self {
        Self {
            length,
            from: 1.0 / radius,
            to: 1.0 / radius,
        }
    }

    pub fn transition(length: f64, from: f64, to: f64) -> Self {
        Self { length, from, to }
    }
}

#[derive(Debug, Clone)]
pub enum Element {
    Plain(Segment),
    /// A turnout. The branch is taken as set when the route is built.
    Switch {
        branches: Vec<Vec<Segment>>,
        set: usize,
    },
}

/// The way ahead as the switches stand now.
#[derive(Debug, Clone, Default)]
pub struct Route(Vec<Segment>);

impl Route {
    pub fn new(elements: &[Element]) -> Self {
        let mut segments = Vec::new();
        for e in elements {
            match e {
                Element::Plain(s) => segments.push(*s),
                Element::Switch { branches, set } => {
                    segments.extend(branches.get(*set).into_iter().flatten())
                }
            }
        }
        Self(segments)
    }

    /// Curvature at distance `s`; straight outside the route.
    pub fn curvature(&self, mut s: f64) -> f64 {
        if s < 0.0 {
            return 0.0;
        }
        for g in &self.0 {
            if s < g.length {
                return g.from + (g.to - g.from) * s / g.length;
            }
            s -= g.length;
        }
        0.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_switch_leads_where_it_is_set() {
        let mut elements = vec![
            Element::Plain(Segment::straight(10.0)),
            Element::Switch {
                branches: vec![
                    vec![Segment::straight(20.0)],
                    vec![Segment::arc(20.0, 50.0)],
                ],
                set: 0,
            },
        ];
        assert_eq!(Route::new(&elements).curvature(15.0), 0.0);
        if let Element::Switch { set, .. } = &mut elements[1] {
            *set = 1;
        }
        assert_eq!(Route::new(&elements).curvature(15.0), 0.02);
    }

    #[test]
    fn a_transition_has_no_step() {
        let r = Route::new(&[
            Element::Plain(Segment::transition(10.0, 0.0, 0.04)),
            Element::Plain(Segment::arc(10.0, 25.0)),
        ]);
        assert!((r.curvature(5.0) - 0.02).abs() < 1e-12);
        assert!((r.curvature(9.999) - r.curvature(10.001)).abs() < 1e-4);
    }
}
