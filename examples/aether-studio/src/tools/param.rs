//! The options of a command, and the presets and order the user gave them.

use eframe::egui::Key;

use crate::app::workbench::LengthUnit;

/// What kind of value an option has. All are stored as `f64`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Kind {
    /// In model units.
    Length,
    /// In degrees.
    Angle,
    Number,
    Count,
    /// 0 or 1.
    Toggle,
    /// Index into the names.
    Choice(&'static [&'static str]),
}

impl Kind {
    pub(crate) fn is_number(self) -> bool {
        !matches!(self, Self::Toggle | Self::Choice(_))
    }
}

/// One option of a running command.
#[derive(Debug, Clone)]
pub struct Param {
    pub id: &'static str,
    pub label: &'static str,
    pub key: Key,
    pub kind: Kind,
    pub value: f64,
    pub min: f64,
    pub max: f64,
    /// Values offered as buttons.
    pub quick: &'static [f64],
    pub help: &'static str,
    /// What 0 stands for, if not for the number.
    pub zero: &'static str,
    /// Where something goes, which is different every time and so not kept.
    pub place: bool,
}

impl Param {
    pub fn new(id: &'static str, label: &'static str, key: Key, kind: Kind, value: f64) -> Self {
        let (min, max) = match kind {
            Kind::Toggle => (0.0, 1.0),
            Kind::Choice(names) => (0.0, names.len() as f64 - 1.0),
            _ => (f64::NEG_INFINITY, f64::INFINITY),
        };
        Self {
            id,
            label,
            key,
            kind,
            value,
            min,
            max,
            quick: &[],
            help: "",
            zero: "",
            place: false,
        }
    }

    pub fn toggle(id: &'static str, label: &'static str, key: Key, on: bool) -> Self {
        Self::new(id, label, key, Kind::Toggle, f64::from(u8::from(on)))
    }

    pub fn range(self, min: f64, max: f64) -> Self {
        Self { min, max, ..self }
    }

    pub fn quick(self, quick: &'static [f64]) -> Self {
        Self { quick, ..self }
    }

    pub fn help(self, help: &'static str) -> Self {
        Self { help, ..self }
    }

    pub fn zero(self, zero: &'static str) -> Self {
        Self { zero, ..self }
    }

    pub fn of_place(self) -> Self {
        Self {
            place: true,
            ..self
        }
    }

    pub fn clamp(&self, v: f64) -> f64 {
        let v = if matches!(self.kind, Kind::Length | Kind::Angle | Kind::Number) {
            v
        } else {
            v.round()
        };
        v.clamp(self.min, self.max)
    }

    /// The choice after (or before) the current one.
    pub fn step(&self, back: bool) -> f64 {
        let n = self.max + 1.0;
        (self.value + if back { n - 1.0 } else { 1.0 }).rem_euclid(n)
    }

    pub(crate) fn text(&self, unit: LengthUnit) -> String {
        if self.value == 0.0 && !self.zero.is_empty() {
            return self.zero.into();
        }
        match self.kind {
            Kind::Length => length_text(self.value, unit),
            Kind::Angle => format!("{:.1}°", self.value),
            Kind::Number => format!("{:.3}", self.value),
            Kind::Count => format!("{:.0}", self.value),
            Kind::Toggle => if self.value > 0.5 { "on" } else { "off" }.into(),
            Kind::Choice(names) => names.get(self.value as usize).copied().unwrap_or("").into(),
        }
    }
}

pub fn length_text(v: f64, unit: LengthUnit) -> String {
    format!("{:.3} {}", v * unit.factor(), unit.suffix())
}

/// A running command as the dialog shows it. The first number is the main one.
#[derive(Debug, Clone)]
pub struct Spec {
    pub tool: &'static str,
    pub title: String,
    pub hint: &'static str,
    pub apply: &'static str,
    pub params: Vec<Param>,
}

impl Spec {
    pub(crate) fn get(&self, id: &str) -> Option<&Param> {
        self.params.iter().find(|p| p.id == id)
    }

    pub(crate) fn main(&self) -> Option<&Param> {
        self.params.iter().find(|p| p.kind.is_number())
    }
}

/// A stored set of values.
#[derive(Debug, Clone, PartialEq)]
pub struct Preset {
    pub tool: String,
    pub name: String,
    pub values: Vec<(String, f64)>,
}

/// How the user has arranged the dialogs.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct CommandPrefs {
    /// Options (tool, option) moved under "More".
    pub hidden: Vec<(String, String)>,
    pub keys: Vec<(String, String, Key)>,
    /// Options of a tool from top to bottom, where changed.
    pub order: Vec<(String, Vec<String>)>,
    pub presets: Vec<Preset>,
    /// Where the user has dragged the dialog to. Without it, a free place is looked for.
    pub place: Option<[f32; 2]>,
}

impl CommandPrefs {
    /// Lines for the preferences file, each starting with `cmd.`.
    pub fn to_lines(&self) -> String {
        let mut out = String::new();
        if let Some([x, y]) = self.place {
            out += &format!("cmd.place={x}/{y}\n");
        }
        for (t, p) in &self.hidden {
            out += &format!("cmd.hide={t}/{p}\n");
        }
        for (t, p, k) in &self.keys {
            out += &format!("cmd.key={t}/{p}/{}\n", k.name());
        }
        for (t, ids) in &self.order {
            out += &format!("cmd.order={t}/{}\n", ids.join(","));
        }
        for p in &self.presets {
            let values: Vec<_> = p.values.iter().map(|(id, v)| format!("{id}:{v}")).collect();
            out += &format!("cmd.preset={}/{}/{}\n", p.tool, p.name, values.join(","));
        }
        out
    }

    /// Reads one line of [`Self::to_lines`]. Lines that make no sense are ignored.
    pub fn read_line(&mut self, key: &str, value: &str) {
        let parts: Vec<&str> = value.split('/').collect();
        match (key, &parts[..]) {
            ("cmd.place", [x, y]) => {
                if let (Ok(x), Ok(y)) = (x.parse::<f32>(), y.parse::<f32>())
                    && x.is_finite()
                    && y.is_finite()
                {
                    self.place = Some([x, y]);
                }
            }
            ("cmd.hide", [t, p]) => self.hidden.push(((*t).into(), (*p).into())),
            ("cmd.key", [t, p, k]) => {
                if let Some(k) = Key::from_name(k) {
                    self.keys.push(((*t).into(), (*p).into(), k));
                }
            }
            ("cmd.order", [t, ids]) => {
                self.order
                    .push(((*t).into(), ids.split(',').map(String::from).collect()));
            }
            ("cmd.preset", [t, name, values]) => {
                let values = values
                    .split(',')
                    .filter_map(|v| {
                        let (id, v) = v.split_once(':')?;
                        Some((
                            id.to_owned(),
                            v.parse::<f64>().ok().filter(|v| v.is_finite())?,
                        ))
                    })
                    .collect();
                self.presets.push(Preset {
                    tool: (*t).into(),
                    name: (*name).into(),
                    values,
                });
            }
            _ => {}
        }
    }

    pub(crate) fn is_hidden(&self, tool: &str, id: &str) -> bool {
        self.hidden.iter().any(|(t, p)| t == tool && p == id)
    }

    /// Puts the options in the user's order and gives them the user's letters.
    pub(crate) fn arrange(&self, spec: &mut Spec) {
        if let Some((_, order)) = self.order.iter().find(|(t, _)| t == spec.tool) {
            spec.params
                .sort_by_key(|p| order.iter().position(|id| id == p.id).unwrap_or(usize::MAX));
        }
        for p in &mut spec.params {
            if let Some((_, _, k)) = self
                .keys
                .iter()
                .find(|(t, id, _)| t == spec.tool && id == p.id)
            {
                p.key = *k;
            }
        }
    }

    /// Gives an option a new letter. An option that had it before takes the old one in return.
    pub(crate) fn rebind(&mut self, spec: &Spec, id: &str, key: Key) {
        let Some(old) = spec.get(id).map(|p| p.key) else {
            return;
        };
        let mut set = |id: &str, key: Key| {
            self.keys.retain(|(t, p, _)| !(t == spec.tool && p == id));
            self.keys.push((spec.tool.into(), id.into(), key));
        };
        if let Some(other) = spec.params.iter().find(|p| p.key == key && p.id != id) {
            set(other.id, old);
        }
        set(id, key);
    }

    pub(crate) fn move_up(&mut self, spec: &Spec, id: &str) {
        let mut ids: Vec<String> = spec.params.iter().map(|p| p.id.to_owned()).collect();
        if let Some(i) = ids.iter().position(|x| x == id).filter(|i| *i > 0) {
            ids.swap(i, i - 1);
        }
        self.order.retain(|(t, _)| t != spec.tool);
        self.order.push((spec.tool.into(), ids));
    }

    pub(crate) fn forget(&mut self, tool: &str) {
        self.hidden.retain(|(t, _)| t != tool);
        self.keys.retain(|(t, _, _)| t != tool);
        self.order.retain(|(t, _)| t != tool);
    }
}
