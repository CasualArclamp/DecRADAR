//! Civil traffic: airways between waypoints for airliners, and low routes for light aircraft.
//!
//! The waypoints are on a grid with a random offset for each one, so the network has no end and is
//! always the same. An aircraft flies from waypoint to waypoint and takes the next airway that
//! needs the smallest turn.

use crate::world::NM;

pub type Node = (i64, i64);

/// A network of routes.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Net {
    /// Distance between the waypoints, metres.
    pub size: f64,
    /// Low routes go to all neighbours, and the map does not show them.
    pub low: bool,
}

/// The part of a route that an aircraft flies now.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Leg {
    pub net: Net,
    pub from: Node,
    pub to: Node,
}

fn hash(a: i64, b: i64) -> f64 {
    let mut h = (a as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ (b as u64).wrapping_mul(0xC2B2_AE3D_27D4_EB4F);
    h = (h ^ (h >> 31)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    h = (h ^ (h >> 29)).wrapping_mul(0x94D0_49BB_1331_11EB);
    ((h ^ (h >> 32)) >> 11) as f64 / (1u64 << 53) as f64
}

impl Net {
    /// `near`: scale of the distances. A small radar gets shorter airways.
    pub fn high(near: f64) -> Self {
        Self { size: 34.0 * NM * near.max(0.3), low: false }
    }
    pub fn low(near: f64) -> Self {
        Self { size: 9.0 * NM * near.max(0.4), low: true }
    }
    pub fn place(&self, n: Node) -> (f64, f64) {
        let k = i64::from(self.low) * 977;
        let at = |i: i64, r: f64| (i as f64 + 0.7 * (r - 0.5)) * self.size;
        (at(n.0, hash(n.0 + k, n.1)), at(n.1, hash(n.0, n.1 + 5000 + k)))
    }
    /// The waypoint nearest to a place, without the random offset.
    pub fn node(&self, x: f64, y: f64) -> Node {
        ((x / self.size).round() as i64, (y / self.size).round() as i64)
    }
    fn linked(&self, a: Node, b: Node) -> bool {
        let (a, b) = (a.min(b), a.max(b));
        match (b.0 - a.0, b.1 - a.1) {
            // Each waypoint has an airway to the east and to the west, so no route ends.
            _ if self.low => true,
            (1, 0) => true,
            (0, 1) => hash(a.0 + 31, a.1 + 77) < 0.4,
            (1, 1) => hash(a.0 + 131, a.1 + 7) < 0.45,
            _ => hash(a.0 + 431, a.1 + 17) < 0.45,
        }
    }
    pub fn links(&self, n: Node) -> impl Iterator<Item = Node> {
        let all = (-1..=1).flat_map(move |i| (-1..=1).map(move |j| (n.0 + i, n.1 + j))).filter(move |m| *m != n);
        all.filter(move |m| self.linked(n, *m))
    }
    /// Both ends of each airway near a place.
    pub fn near(&self, x: f64, y: f64, reach: f64) -> Vec<[(f64, f64); 2]> {
        let (c, k) = (self.node(x, y), (reach / self.size).ceil() as i64);
        let nodes = (-k..=k).flat_map(|i| (-k..=k).map(move |j| (c.0 + i, c.1 + j)));
        nodes.flat_map(|n| self.links(n).filter(move |m| *m > n).map(move |m| [self.place(n), self.place(m)])).collect()
    }
}

impl Leg {
    pub fn course(&self) -> f64 {
        let (a, b) = (self.net.place(self.from), self.net.place(self.to));
        (b.0 - a.0).atan2(b.1 - a.1)
    }
    /// The leg after this one.
    pub fn next(&self) -> Leg {
        let now = self.course();
        let turn = |n: &Node| crate::dsp::wrap(Leg { from: self.to, to: *n, ..*self }.course() - now).abs();
        let to = self.net.links(self.to).filter(|n| *n != self.from).min_by(|a, b| turn(a).total_cmp(&turn(b)));
        Leg { from: self.to, to: to.unwrap_or(self.from), ..*self }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn routes_do_not_end_or_turn_back() {
        for net in [Net::high(1.0), Net::low(1.0)] {
            for i in 0..40 {
                let from = (i % 7, i / 7);
                let to = net.links(from).next().unwrap();
                let mut leg = Leg { net, from, to };
                for _ in 0..60 {
                    let n = leg.next();
                    assert_eq!(n.from, leg.to);
                    assert_ne!(n.to, leg.from);
                    assert!(net.linked(n.from, n.to) && net.linked(n.to, n.from));
                    leg = n;
                }
            }
        }
    }
}
