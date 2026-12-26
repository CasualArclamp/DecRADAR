//! Planes, buildings and ships of the SAR ground: grids of heights and of reflection values,
//! made by `tools/models.py` from 3D models of the FlightGear project (docs/CREDITS.md).

use std::sync::LazyLock;

pub struct Model {
    pub name: &'static str,
    /// Cells from the nose to the tail, and across.
    rows: usize,
    cols: usize,
    cell: f64,
    top: f32,
    height: &'static [u8],
    /// 0: no surface. 1: smooth. 255: edges and small parts.
    rough: &'static [u8],
    /// The same two grids of the lower side. Only aircraft have them.
    below: Option<(&'static [u8], &'static [u8])>,
}

static DATA: &[u8] = include_bytes!("models.bin");
/// The lower sides of the aircraft, in the order of `ALL`.
static BELLIES: &[u8] = include_bytes!("bellies.bin");

/// All models, in the order of the file.
pub static ALL: LazyLock<Vec<Model>> = LazyLock::new(|| {
    let (mut at, mut low) = (0, 0);
    let mut take = |n: usize| {
        at += n;
        &DATA[at - n..at]
    };
    let u16 = |b: &[u8]| usize::from(u16::from_le_bytes([b[0], b[1]]));
    let f32 = |b: &[u8]| f32::from_le_bytes([b[0], b[1], b[2], b[3]]);
    let n = take(4)[0];
    (0..n)
        .map(|i| {
            let name = std::str::from_utf8(take(16)).unwrap_or("").trim_end_matches('\0');
            let (rows, cols) = (u16(take(2)), u16(take(2)));
            let (cell, top) = (f64::from(f32(take(4))), f32(take(4)));
            let n = rows * cols;
            let below = (i <= UH60 as u8 || i >= B737 as u8).then(|| {
                low += 2 * n;
                (&BELLIES[low - 2 * n..low - n], &BELLIES[low - n..low])
            });
            Model { name, rows, cols, cell, top, height: take(n), rough: take(n), below }
        })
        .collect()
});

// Places in `ALL`. A test compares them with the names.
pub const B757: usize = 0;
pub const B747: usize = 1;
pub const ATR72: usize = 2;
pub const C130: usize = 3;
pub const KC135: usize = 4;
pub const B52: usize = 5;
pub const F15: usize = 6;
pub const F16: usize = 7;
pub const A10: usize = 8;
pub const UH60: usize = 9;
pub const TOWER: usize = 10;
pub const HANGAR: usize = 12;
pub const TERMINAL: usize = 18;
pub const HOUSE: usize = 19;
pub const TERRACE: usize = 22;
pub const FLATS: usize = 23;
pub const SHOPS: usize = 25;
pub const HOTEL: usize = 26;
pub const OFFICE: usize = 27;
pub const CONTAINERS: usize = 28;
pub const TANK: usize = 29;
pub const SHIP: usize = 30;
pub const B737: usize = 34;
pub const CESSNA: usize = 35;
pub const MIG29: usize = 36;
pub const SU33: usize = 37;

impl Model {
    /// Length and width, metres.
    pub fn size(&self) -> (f64, f64) {
        (self.rows as f64 * self.cell, self.cols as f64 * self.cell)
    }

    /// Lowest and highest surface of an aircraft at a place from the middle, metres.
    pub fn solid(&self, u: f64, v: f64) -> Option<(f32, f32)> {
        let i = self.cell_at(u, v)?;
        let k = self.top / 255.0;
        Some((self.below.filter(|b| b.1[i] > 0).map_or(0.0, |b| f32::from(b.0[i]) * k), f32::from(self.height[i]) * k))
    }

    /// Height and roughness of the lower side.
    pub fn under(&self, u: f64, v: f64) -> Option<(f32, f32)> {
        let i = self.cell_at(u, v)?;
        let (h, m) = self.below.map(|b| (b.0[i], b.1[i])).filter(|b| b.1 > 0)?;
        Some((f32::from(h) / 255.0 * self.top, f32::from(m - 1) / 254.0))
    }

    fn cell_at(&self, u: f64, v: f64) -> Option<usize> {
        let (r, c) = (u / self.cell + self.rows as f64 / 2.0, v / self.cell + self.cols as f64 / 2.0);
        let i = (r >= 0.0 && c >= 0.0 && r < self.rows as f64 && c < self.cols as f64).then(|| r as usize * self.cols + c as usize)?;
        (self.rough[i] > 0).then_some(i)
    }

    /// Height in metres and roughness (0 to 1) at a place from the middle.
    /// `u` goes from the nose to the tail, and `v` goes across.
    pub fn at(&self, u: f64, v: f64) -> Option<(f32, f32)> {
        let (r, c) = (u / self.cell + self.rows as f64 / 2.0, v / self.cell + self.cols as f64 / 2.0);
        if r < 0.0 || c < 0.0 || r >= self.rows as f64 || c >= self.cols as f64 {
            return None;
        }
        let i = r as usize * self.cols + c as usize;
        let m = self.rough[i];
        if m == 0 {
            return None;
        }
        // Interpolate a smooth surface, but keep steps and edges.
        let (fr, fc) = (r - 0.5, c - 0.5);
        let (r0, c0) = (fr.max(0.0) as usize, fc.max(0.0) as usize);
        let (r1, c1) = ((r0 + 1).min(self.rows - 1), (c0 + 1).min(self.cols - 1));
        let near = [r0 * self.cols + c0, r0 * self.cols + c1, r1 * self.cols + c0, r1 * self.cols + c1];
        let h = near.map(|k| f32::from(self.height[k]));
        let (lo, hi) = h.iter().fold((f32::MAX, 0f32), |a, v| (a.0.min(*v), a.1.max(*v)));
        let level = if near.iter().all(|k| self.rough[*k] > 0) && (hi - lo) / 255.0 * self.top < 0.7 {
            let (y, x) = ((fr - r0 as f64).clamp(0.0, 1.0) as f32, (fc - c0 as f64).clamp(0.0, 1.0) as f32);
            (h[0] * (1.0 - x) + h[1] * x) * (1.0 - y) + (h[2] * (1.0 - x) + h[3] * x) * y
        } else {
            f32::from(self.height[i])
        };
        Some((level / 255.0 * self.top, f32::from(m - 1) / 254.0))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn names_and_sizes() {
        for (i, name) in [(B757, "757"), (B747, "747"), (ATR72, "ATR-72"), (C130, "C-130"), (KC135, "KC-135"), (B52, "B-52"), (F15, "F-15"), (F16, "F-16"), (A10, "A-10"), (UH60, "UH-60"), (TOWER, "tower a"), (HANGAR, "hangar a"), (TERMINAL, "terminal"), (HOUSE, "house a"), (TERRACE, "terrace"), (FLATS, "flats a"), (SHOPS, "shops"), (HOTEL, "hotel"), (OFFICE, "office"), (CONTAINERS, "containers"), (TANK, "tank"), (SHIP, "container ship"), (B737, "737"), (CESSNA, "Cessna")] {
            assert_eq!(ALL[i].name, name);
        }
        assert_eq!((ALL[MIG29].name, ALL[SU33].name), ("MiG-29", "Su-33"));
        assert_eq!(ALL.len(), SU33 + 1);
        assert_eq!(ALL.iter().filter_map(|m| m.below).map(|b| 2 * b.0.len()).sum::<usize>(), BELLIES.len());
        // The engines of a 757 hang below the wing: the lower side is much lower than the wing.
        let m = &ALL[B757];
        let gap = |v: f64| (-80..80).filter_map(|i| m.solid(f64::from(i) * 0.25, v)).map(|s| s.0).fold(f32::MAX, f32::min);
        assert!(gap(6.6) < gap(11.0) - 1.0 && gap(-6.6) < gap(-11.0) - 1.0, "{} {}", gap(6.6), gap(11.0));
        // The real 747-400 is 70.7 m long and 64.4 m wide, with a tail of 19.4 m.
        let m = &ALL[B747];
        assert!((m.size().0 - 70.7).abs() < 1.5 && (m.size().1 - 64.4).abs() < 1.5 && (m.top - 19.4).abs() < 1.0);
        // The real 737-800 is 39.5 m long and 35.8 m wide with winglets.
        let s = ALL[B737].size();
        assert!((s.0 - 39.5).abs() < 1.0 && (s.1 - 35.8).abs() < 1.0);
        // The fuselage is in the middle, and the tail fin is behind.
        assert!(m.at(0.0, 0.0).unwrap().0 > 6.0 && m.at(31.0, 0.0).unwrap().0 > 12.0 && m.at(-34.0, 25.0).is_none());
    }
}
