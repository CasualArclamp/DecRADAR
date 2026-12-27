//! The settings that the program remembers. It writes them to a file beside the exe, and it reads
//! them at a start with no options.
use super::{Options, Skin, Tab};
use crate::engine::Controls;
use crate::radars::RADARS;
use crate::sim::Mix;
use std::path::PathBuf;

#[derive(Clone, PartialEq, Default, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct Saved {
    pub controls: Controls,
    pub mix: Mix,
    pub truth: bool,
    pub hint: bool,
    pub tab: Tab,
    pub height: bool,
    pub metric: bool,
    pub skin: Option<Skin>,
    pub grey_maps: bool,
    pub sector: bool,
}

impl Saved {
    pub const FILE: &'static str = "decradar-settings.json";

    fn path() -> Option<PathBuf> {
        Some(std::env::current_exe().ok()?.parent()?.join(Self::FILE))
    }

    /// The settings of the last run. None: no file, or a file that this version cannot read.
    pub fn load() -> Option<Saved> {
        Self::read(&std::fs::read_to_string(Self::path()?).ok()?)
    }

    pub fn read(text: &str) -> Option<Saved> {
        let mut s: Saved = serde_json::from_str(text).ok()?;
        let c = &mut s.controls;
        // The radar starts in its scan and it runs. A file from a later version can have a radar
        // that this version does not know.
        (c.paused, c.steer) = (false, None);
        c.radar = c.radar.filter(|i| *i < RADARS.len());
        *c = c.fit();
        Some(s)
    }

    pub fn text(&self) -> String {
        serde_json::to_string_pretty(self).unwrap_or_default()
    }

    /// Write the file. A folder that the program cannot write is not an error: the settings are then lost.
    pub fn save(&self) {
        if let Some(p) = Self::path() {
            let _ = std::fs::write(p, self.text());
        }
    }

    pub fn apply(self, o: &mut Options) {
        (o.controls, o.mix, o.truth, o.hint, o.tab, o.height) = (self.controls, self.mix, self.truth, self.hint, self.tab, self.height);
        (o.metric, o.skin, o.grey_maps, o.sector) = (self.metric, self.skin, self.grey_maps, self.sector);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wave::Mode;

    /// The text of the settings gives the same settings again. A file with only some of the values, or with
    /// values that this version does not know, gives the usual values for the others.
    #[test]
    fn round_trip() {
        let mut s = Saved { sector: true, metric: true, skin: Some(Skin::Green), tab: Tab::View, ..Default::default() };
        s.controls = Controls { mode: Mode::Hprf, radar: Some(4), timeout: 16.0, bars: 2, ..s.controls }.fit();
        s.mix.volume = 0.25;
        let back = Saved::read(&s.text()).unwrap();
        assert!(back == s);
        let part = Saved::read(r#"{"sector": true, "later": 5, "controls": {"bars": 2, "radar": 99, "paused": true}}"#).unwrap();
        assert!(part.sector && part.controls.bars == 2 && part.controls.radar.is_none() && !part.controls.paused);
        assert_eq!(part.mix, Mix::default());
        assert!(Saved::read("not a file").is_none());
    }
}
