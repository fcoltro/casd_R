//! Multi-Variant Design Configurations & Part Families Table Engine
//! (`#![forbid(unsafe_code)]`, pure Rust).
//!
//! Enables SolidWorks/Onshape-style multi-configuration mechanical part families driven by:
//! - Per-configuration `fx` symbolic formula expression overrides (`formula_overrides`)
//! - Per-configuration parametric feature suppression matrices (`suppressed_features`)
//! - Live persistent-TNP rebuilds, exact volume/mass comparison across all variants,
//!   spreadsheet-compatible CSV import/export, and batch STEP AP242 / binary STL export.

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::path::Path;

use kernel_io::{export_brep_solid_step, export_mesh_stl_binary, export_trimmed_brep_step};
use kernel_mesh::compute_mass_properties;

use crate::document::{BodyKind, StudioDoc};
use crate::features::ParametricFeature;
use crate::workbenches::{FormulaRow, FormulaSheetState};

/// Target file format for one-click Batch Export across all Design Table configurations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BatchExportFormat {
    StepAp242,
    BinaryStl,
}

impl BatchExportFormat {
    pub fn ext(self) -> &'static str {
        match self {
            Self::StepAp242 => "step",
            Self::BinaryStl => "stl",
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::StepAp242 => "STEP AP242",
            Self::BinaryStl => "Binary STL",
        }
    }
}

/// One named variant inside the Part Family / Design Configurations Table.
#[derive(Debug, Clone, PartialEq)]
pub struct PartConfiguration {
    pub id: u64,
    pub name: String,
    pub part_number: String,
    pub description: String,
    /// Overrides applied on top of `ConfigurationTableState::base_formulas` (var_name -> expr).
    pub formula_overrides: BTreeMap<String, String>,
    /// Per-feature suppression overrides keyed by `ParametricFeature::id` (`true` = suppressed).
    pub suppressed_features: BTreeMap<u64, bool>,
    /// Cached exact solid volume (model cubic units) computed on last activation / Evaluate All.
    pub cached_volume: Option<f64>,
    /// Cached mass in grams (`volume * density_g_cm3`).
    pub cached_mass_g: Option<f64>,
    pub cached_bodies: usize,
    pub cached_errors: usize,
}

impl PartConfiguration {
    pub fn new(id: u64, name: impl Into<String>, part_number: impl Into<String>) -> Self {
        Self {
            id,
            name: name.into(),
            part_number: part_number.into(),
            description: String::new(),
            formula_overrides: BTreeMap::new(),
            suppressed_features: BTreeMap::new(),
            cached_volume: None,
            cached_mass_g: None,
            cached_bodies: 0,
            cached_errors: 0,
        }
    }
}

/// Complete state of the Multi-Variant Design Configurations / Part Families Table.
#[derive(Debug, Clone)]
pub struct ConfigurationTableState {
    pub open: bool,
    pub configs: Vec<PartConfiguration>,
    pub active_id: u64,
    pub next_id: u64,
    /// Baseline `fx` expressions preserved so switching back to Default restores original values.
    pub base_formulas: BTreeMap<String, String>,
    pub new_name: String,
    /// Material density in g/cm³ used to compare part family mass across variants (Al 6061 = 2.70).
    pub density_g_cm3: f64,
    pub last_status: String,
}

impl Default for ConfigurationTableState {
    fn default() -> Self {
        let mut def = PartConfiguration::new(1, "Default", "AETH-100-STD");
        def.description = "Baseline parametric configuration".into();
        Self {
            open: false,
            configs: vec![def],
            active_id: 1,
            next_id: 2,
            base_formulas: BTreeMap::new(),
            new_name: String::new(),
            density_g_cm3: 2.70,
            last_status: "Default configuration active".into(),
        }
    }
}

impl ConfigurationTableState {
    /// Ensures `next_id` stays strictly above every loaded configuration ID and at least one config exists.
    pub fn sync_next_id(&mut self) {
        if self.configs.is_empty() {
            *self = Self::default();
            return;
        }
        let max_id = self.configs.iter().map(|c| c.id).max().unwrap_or(0);
        self.next_id = self.next_id.max(max_id + 1);
        if !self.configs.iter().any(|c| c.id == self.active_id) {
            self.active_id = self.configs[0].id;
        }
        if !self.density_g_cm3.is_finite() || self.density_g_cm3 <= 0.01 {
            self.density_g_cm3 = 2.70;
        }
    }

    pub fn active_config(&self) -> Option<&PartConfiguration> {
        self.configs.iter().find(|c| c.id == self.active_id)
    }

    #[allow(dead_code)]
    pub fn active_config_mut(&mut self) -> Option<&mut PartConfiguration> {
        let aid = self.active_id;
        self.configs.iter_mut().find(|c| c.id == aid)
    }

    pub fn active_name(&self) -> &str {
        self.active_config()
            .map(|c| c.name.as_str())
            .unwrap_or("Default")
    }

    #[allow(dead_code)]
    pub fn active_part_number(&self) -> &str {
        self.active_config()
            .map(|c| c.part_number.as_str())
            .unwrap_or("AETH-100-STD")
    }

    /// Snapshots any formula variable currently present in `formulas` that isn't yet tracked in `base_formulas`.
    pub fn capture_baseline_formulas(&mut self, formulas: &FormulaSheetState) {
        for row in &formulas.rows {
            let k = row.name.trim();
            if !k.is_empty() && !self.base_formulas.contains_key(k) {
                self.base_formulas.insert(k.to_string(), row.expr.clone());
            }
        }
    }

    /// Updates baseline formula expressions when the user edits `FormulaSheetState` while on a non-overridden key.
    pub fn sync_formula_edit_to_active(&mut self, formulas: &FormulaSheetState) {
        let active_idx = self.configs.iter().position(|c| c.id == self.active_id);
        for row in &formulas.rows {
            let k = row.name.trim();
            if k.is_empty() {
                continue;
            }
            if !self.base_formulas.contains_key(k) {
                self.base_formulas.insert(k.to_string(), row.expr.clone());
            } else if let Some(idx) = active_idx {
                let base_expr = self.base_formulas.get(k).map(String::as_str).unwrap_or("");
                if self.configs[idx].formula_overrides.contains_key(k) {
                    if row.expr == base_expr {
                        self.configs[idx].formula_overrides.remove(k);
                    } else {
                        self.configs[idx]
                            .formula_overrides
                            .insert(k.to_string(), row.expr.clone());
                    }
                } else if idx == 0 {
                    // Edits on Default without an explicit override update baseline directly
                    self.base_formulas.insert(k.to_string(), row.expr.clone());
                }
            }
        }
    }

    /// Adds a new named configuration (optionally cloning formula & suppression overrides from the active variant).
    pub fn add_configuration(
        &mut self,
        name: impl Into<String>,
        part_number: impl Into<String>,
        clone_from_active: bool,
    ) -> u64 {
        self.sync_next_id();
        let id = self.next_id;
        self.next_id += 1;
        let name_s = name.into();
        let pn_s = part_number.into();
        let mut cfg = if clone_from_active {
            if let Some(cur) = self.active_config().cloned() {
                let mut dup = cur;
                dup.id = id;
                dup.name = name_s;
                dup.part_number = pn_s;
                dup.cached_volume = None;
                dup.cached_mass_g = None;
                dup
            } else {
                PartConfiguration::new(id, name_s, pn_s)
            }
        } else {
            PartConfiguration::new(id, name_s, pn_s)
        };
        if cfg.part_number.trim().is_empty() {
            cfg.part_number = format!("AETH-100-V{id}");
        }
        self.configs.push(cfg);
        id
    }

    /// Deletes a configuration by ID (prevents removing the sole remaining configuration).
    pub fn delete_configuration(&mut self, id: u64) -> Result<String, String> {
        if self.configs.len() <= 1 {
            return Err("At least one configuration must remain in the Design Table".into());
        }
        let Some(pos) = self.configs.iter().position(|c| c.id == id) else {
            return Err(format!("Configuration #{id} not found"));
        };
        let removed = self.configs.remove(pos);
        if self.active_id == id {
            self.active_id = self.configs[0].id;
        }
        Ok(format!("Deleted configuration '{}'", removed.name))
    }

    /// Activates `cfg_id`, applies its `fx` formula overrides & feature suppression matrix,
    /// rebuilds the parametric feature tree using Persistent Topological Naming (`ProvenanceDag`),
    /// and caches exact mass/volume metrics.
    pub fn apply_to_workspace(
        &mut self,
        cfg_id: u64,
        doc: &mut StudioDoc,
        formulas: &mut FormulaSheetState,
    ) -> Result<(usize, usize), String> {
        self.sync_next_id();
        self.capture_baseline_formulas(formulas);

        let Some(cfg_idx) = self.configs.iter().position(|c| c.id == cfg_id) else {
            return Err(format!("Configuration #{cfg_id} not found"));
        };
        self.active_id = cfg_id;
        let cfg_name = self.configs[cfg_idx].name.clone();
        let overrides = self.configs[cfg_idx].formula_overrides.clone();
        let sup_map = self.configs[cfg_idx].suppressed_features.clone();

        // 1. Reset every known variable to baseline, then apply this configuration's overrides
        for row in &mut formulas.rows {
            let k = row.name.trim().to_string();
            if let Some(ov) = overrides.get(&k) {
                row.expr = ov.clone();
            } else if let Some(base) = self.base_formulas.get(&k) {
                row.expr = base.clone();
            }
        }
        // Create any override keys that don't yet exist in FormulaSheetState (e.g., from CSV import)
        for (k, v) in &overrides {
            if !formulas.rows.iter().any(|r| r.name.trim() == k.as_str()) {
                formulas.rows.push(FormulaRow {
                    name: k.clone(),
                    expr: v.clone(),
                });
            }
        }
        formulas.recompute();
        if let Some(err) = &formulas.error {
            let msg = format!("Config '{cfg_name}' formula error: {err}");
            self.last_status = msg.clone();
            return Err(msg);
        }

        // 2. Apply per-feature suppression overrides cleanly
        for feat in &mut doc.features {
            if let Some(&sup) = sup_map.get(&feat.id) {
                feat.suppressed = sup;
            } else {
                feat.suppressed = false;
            }
        }

        // 3. Deterministically rebuild parametric feature tree with 4-tier Persistent TNP!
        let (ok_cnt, err_cnt) = doc.rebuild_features(formulas);
        let vol = compute_scene_total_volume(doc);
        let mass_g = vol * self.density_g_cm3;
        let body_cnt = doc.bodies.len();

        let cfg = &mut self.configs[cfg_idx];
        cfg.cached_volume = Some(vol);
        cfg.cached_mass_g = Some(mass_g);
        cfg.cached_bodies = body_cnt;
        cfg.cached_errors = err_cnt;

        self.last_status = format!(
            "Active: '{cfg_name}' · {ok_cnt} ok, {err_cnt} err · Vol {vol:.2} · Mass {mass_g:.1} g"
        );
        Ok((ok_cnt, err_cnt))
    }

    /// Evaluates every configuration in the Design Table, populates mass/volume/error telemetry
    /// for side-by-side comparison, and restores the originally active configuration cleanly.
    pub fn evaluate_all(
        &mut self,
        doc: &mut StudioDoc,
        formulas: &mut FormulaSheetState,
    ) -> Result<String, String> {
        self.sync_next_id();
        self.capture_baseline_formulas(formulas);
        let orig_active = self.active_id;
        let ids: Vec<u64> = self.configs.iter().map(|c| c.id).collect();
        let mut total_errs = 0usize;
        for id in ids {
            match self.apply_to_workspace(id, doc, formulas) {
                Ok((_, errs)) => total_errs += errs,
                Err(_) => total_errs += 1,
            }
        }
        let _ = self.apply_to_workspace(orig_active, doc, formulas);
        let summary = format!(
            "Evaluated {} configuration(s) ({} total feature error(s))",
            self.configs.len(),
            total_errs
        );
        self.last_status = summary.clone();
        Ok(summary)
    }

    /// Generates a classic 3-variant parametric family (`Compact 0.75x`, `Default`, `Heavy-Duty 1.35x`)
    /// scaling numeric baseline `fx` parameters cleanly.
    pub fn generate_three_size_family(
        &mut self,
        doc: &StudioDoc,
        formulas: &FormulaSheetState,
    ) -> String {
        self.sync_next_id();
        self.capture_baseline_formulas(formulas);

        let base_snapshot = self.base_formulas.clone();
        let scale_overrides = |factor: f64| -> BTreeMap<String, String> {
            let mut map = BTreeMap::new();
            for row in &formulas.rows {
                let k = row.name.trim();
                if k.is_empty() {
                    continue;
                }
                let base_expr = base_snapshot
                    .get(k)
                    .map(String::as_str)
                    .unwrap_or(row.expr.trim());
                if let Ok(num) = base_expr.trim().parse::<f64>() {
                    let scaled = (num * factor * 1000.0).round() / 1000.0;
                    map.insert(k.to_string(), format!("{scaled}"));
                }
            }
            map
        };

        let mut added = 0usize;
        if !self.configs.iter().any(|c| c.name == "Compact") {
            let id = self.add_configuration("Compact", "AETH-100-SM", false);
            if let Some(c) = self.configs.iter_mut().find(|c| c.id == id) {
                c.description = "0.75× compact light-duty variant".into();
                c.formula_overrides = scale_overrides(0.75);
                // If there's a secondary fillet/chamfer feature, optionally suppress in Compact preview
                if let Some(f) = doc.features.iter().find(|f| f.op == "chamfer_edges") {
                    c.suppressed_features.insert(f.id, true);
                }
            }
            added += 1;
        }
        if !self.configs.iter().any(|c| c.name == "Heavy-Duty") {
            let id = self.add_configuration("Heavy-Duty", "AETH-100-HD", false);
            if let Some(c) = self.configs.iter_mut().find(|c| c.id == id) {
                c.description = "1.35× reinforced heavy-duty variant".into();
                c.formula_overrides = scale_overrides(1.35);
            }
            added += 1;
        }
        let msg = if added > 0 {
            format!("Generated {added} size variant(s) in Design Table")
        } else {
            "3-Size Family variants (Compact / Default / Heavy-Duty) already present".into()
        };
        self.last_status = msg.clone();
        msg
    }

    /// Exports the full Part Family Design Table as spreadsheet-compatible CSV.
    /// Formula columns use `$var_name` headers and feature suppression columns use `@F<id>` headers.
    pub fn export_csv(
        &self,
        formulas: &FormulaSheetState,
        features: &[ParametricFeature],
    ) -> String {
        let mut var_names: Vec<String> = formulas
            .rows
            .iter()
            .map(|r| r.name.trim().to_string())
            .filter(|s| !s.is_empty())
            .collect();
        for cfg in &self.configs {
            for k in cfg.formula_overrides.keys() {
                if !var_names.contains(k) {
                    var_names.push(k.clone());
                }
            }
        }

        let mut out = String::new();
        out.push_str("Configuration,PartNumber,Description");
        for v in &var_names {
            let _ = write!(out, ",${v}");
        }
        for f in features {
            let _ = write!(out, ",@F{}", f.id);
        }
        out.push_str(",Bodies,Volume,Mass_g,Errors\n");

        for cfg in &self.configs {
            let _ = write!(
                out,
                "{},{},{}",
                csv_escape(&cfg.name),
                csv_escape(&cfg.part_number),
                csv_escape(&cfg.description)
            );
            for v in &var_names {
                let expr = cfg
                    .formula_overrides
                    .get(v)
                    .or_else(|| self.base_formulas.get(v))
                    .map(String::as_str)
                    .unwrap_or("");
                let _ = write!(out, ",{}", csv_escape(expr));
            }
            for f in features {
                let state = if cfg.suppressed_features.get(&f.id).copied().unwrap_or(false) {
                    "S"
                } else {
                    "U"
                };
                let _ = write!(out, ",{state}");
            }
            let vol_s = cfg
                .cached_volume
                .map(|v| format!("{v:.4}"))
                .unwrap_or_default();
            let mass_s = cfg
                .cached_mass_g
                .map(|m| format!("{m:.2}"))
                .unwrap_or_default();
            let _ = writeln!(
                out,
                ",{},{vol_s},{mass_s},{}",
                cfg.cached_bodies, cfg.cached_errors
            );
        }
        out
    }

    /// Imports / updates Part Family configurations from a spreadsheet CSV file.
    pub fn import_csv(&mut self, csv_text: &str) -> Result<usize, String> {
        let mut lines = csv_text
            .lines()
            .map(str::trim)
            .filter(|l| !l.is_empty());
        let Some(header_line) = lines.next() else {
            return Err("CSV file is empty".into());
        };
        let headers = parse_csv_line(header_line);
        if headers.is_empty() {
            return Err("CSV header row is empty".into());
        }

        let mut var_cols: Vec<(usize, String)> = Vec::new();
        let mut feat_cols: Vec<(usize, u64)> = Vec::new();
        let mut name_col = 0usize;
        let mut pn_col: Option<usize> = None;
        let mut desc_col: Option<usize> = None;

        for (i, h) in headers.iter().enumerate() {
            let ht = h.trim();
            if ht.eq_ignore_ascii_case("Configuration") || ht.eq_ignore_ascii_case("Name") {
                name_col = i;
            } else if ht.eq_ignore_ascii_case("PartNumber") || ht.eq_ignore_ascii_case("Part No") {
                pn_col = Some(i);
            } else if ht.eq_ignore_ascii_case("Description") {
                desc_col = Some(i);
            } else if let Some(var_name) = ht.strip_prefix('$') {
                let vn = var_name.trim();
                if !vn.is_empty() {
                    var_cols.push((i, vn.to_string()));
                }
            } else if let Some(rest) = ht.strip_prefix("@F").or_else(|| ht.strip_prefix("@f")) {
                let id_str = rest.split(':').next().unwrap_or("").trim();
                if let Ok(fid) = id_str.parse::<u64>() {
                    feat_cols.push((i, fid));
                }
            }
        }

        let mut imported = 0usize;
        for line in lines {
            let cols = parse_csv_line(line);
            let name = cols.get(name_col).map(|s| s.trim()).unwrap_or("");
            if name.is_empty() {
                continue;
            }
            let pn = pn_col
                .and_then(|c| cols.get(c))
                .map(|s| s.trim().to_string())
                .unwrap_or_default();
            let desc = desc_col
                .and_then(|c| cols.get(c))
                .map(|s| s.trim().to_string())
                .unwrap_or_default();

            let cfg_id = if let Some(existing) = self.configs.iter().find(|c| c.name == name) {
                existing.id
            } else {
                self.add_configuration(name, pn.clone(), false)
            };

            if let Some(cfg) = self.configs.iter_mut().find(|c| c.id == cfg_id) {
                if !pn.is_empty() {
                    cfg.part_number = pn;
                }
                if !desc.is_empty() {
                    cfg.description = desc;
                }
                for (ci, vname) in &var_cols {
                    if let Some(val) = cols.get(*ci).map(|s| s.trim())
                        && !val.is_empty()
                    {
                        let is_base = self
                            .base_formulas
                            .get(vname)
                            .is_some_and(|b| b.trim() == val);
                        if is_base {
                            cfg.formula_overrides.remove(vname);
                        } else {
                            cfg.formula_overrides.insert(vname.clone(), val.to_string());
                        }
                    }
                }
                for (ci, fid) in &feat_cols {
                    if let Some(flag) = cols.get(*ci).map(|s| s.trim()) {
                        let sup = matches!(
                            flag.to_ascii_uppercase().as_str(),
                            "S" | "SUPPRESSED" | "1" | "TRUE" | "YES"
                        );
                        if sup {
                            cfg.suppressed_features.insert(*fid, true);
                        } else {
                            cfg.suppressed_features.remove(fid);
                        }
                    }
                }
                imported += 1;
            }
        }
        if imported == 0 {
            return Err("No valid configuration rows found in CSV".into());
        }
        self.last_status = format!("Imported {imported} configuration(s) from CSV");
        Ok(imported)
    }

    /// Batch exports every configuration in the Design Table as STEP AP242 or Binary STL files
    /// inside `out_dir`, restoring the active configuration afterward.
    pub fn batch_export_to_dir(
        &mut self,
        out_dir: &Path,
        format: BatchExportFormat,
        doc: &mut StudioDoc,
        formulas: &mut FormulaSheetState,
    ) -> Result<(usize, Vec<String>), String> {
        self.sync_next_id();
        std::fs::create_dir_all(out_dir)
            .map_err(|e| format!("Failed to create export folder: {e}"))?;

        let orig_active = self.active_id;
        let snapshot: Vec<(u64, String, String)> = self
            .configs
            .iter()
            .map(|c| (c.id, c.name.clone(), c.part_number.clone()))
            .collect();
        let mut written = Vec::new();

        for (cid, cname, cpn) in snapshot {
            let _ = self.apply_to_workspace(cid, doc, formulas);
            let stem = if cpn.trim().is_empty() {
                sanitize_filename(&cname)
            } else {
                format!("{}_{}", sanitize_filename(&cpn), sanitize_filename(&cname))
            };
            let fname = format!("{stem}.{}", format.ext());
            let path = out_dir.join(&fname);

            match format {
                BatchExportFormat::StepAp242 => {
                    let step_opt = doc.bodies.iter().find_map(|b| match &b.kind {
                        BodyKind::SolidBRep { brep, solid } => {
                            Some(export_brep_solid_step(&stem, brep, *solid))
                        }
                        BodyKind::CurvedTrimmed { tbrep, solid } => {
                            Some(export_trimmed_brep_step(&stem, tbrep, &solid.faces))
                        }
                        _ => None,
                    });
                    if let Some(step_txt) = step_opt {
                        std::fs::write(&path, step_txt)
                            .map_err(|e| format!("Failed writing {fname}: {e}"))?;
                        written.push(fname);
                    }
                }
                BatchExportFormat::BinaryStl => {
                    let mut all_pos = Vec::new();
                    let mut all_tris = Vec::new();
                    for b in &doc.bodies {
                        if !b.visible || b.cache.triangles.is_empty() {
                            continue;
                        }
                        let off = all_pos.len() as u32;
                        all_pos.extend_from_slice(&b.cache.positions);
                        for &[a, bb, cc] in &b.cache.triangles {
                            all_tris.push([a + off, bb + off, cc + off]);
                        }
                    }
                    if !all_tris.is_empty() {
                        let stl_bytes = export_mesh_stl_binary(&stem, &all_pos, &all_tris);
                        std::fs::write(&path, stl_bytes)
                            .map_err(|e| format!("Failed writing {fname}: {e}"))?;
                        written.push(fname);
                    }
                }
            }
        }

        let _ = self.apply_to_workspace(orig_active, doc, formulas);
        self.last_status = format!(
            "Batch exported {} {} file(s) to {}",
            written.len(),
            format.label(),
            out_dir.display()
        );
        Ok((written.len(), written))
    }
}

/// Computes exact total signed volume across all visible solid/closed bodies in `doc`.
pub fn compute_scene_total_volume(doc: &StudioDoc) -> f64 {
    let mut total = 0.0;
    for b in &doc.bodies {
        if !b.visible {
            continue;
        }
        let v = match &b.kind {
            BodyKind::SolidBRep { brep, solid } => brep.solid_volume(*solid).abs(),
            _ if !b.cache.triangles.is_empty() => {
                compute_mass_properties(&b.cache.positions, &b.cache.triangles, 1.0)
                    .volume
                    .abs()
            }
            _ => 0.0,
        };
        total += v;
    }
    total
}

fn csv_escape(s: &str) -> String {
    if s.contains(',') || s.contains('"') || s.contains('\n') {
        format!("\"{}\"", s.replace('"', "\"\""))
    } else {
        s.to_string()
    }
}

fn parse_csv_line(line: &str) -> Vec<String> {
    let mut out = Vec::new();
    let mut cur = String::new();
    let mut in_quotes = false;
    let mut chars = line.chars().peekable();
    while let Some(ch) = chars.next() {
        if in_quotes {
            if ch == '"' {
                if chars.peek() == Some(&'"') {
                    chars.next();
                    cur.push('"');
                } else {
                    in_quotes = false;
                }
            } else {
                cur.push(ch);
            }
        } else if ch == '"' {
            in_quotes = true;
        } else if ch == ',' {
            out.push(std::mem::take(&mut cur));
        } else {
            cur.push(ch);
        }
    }
    out.push(cur);
    out
}

fn sanitize_filename(s: &str) -> String {
    let clean: String = s
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '-' || c == '_' {
                c
            } else {
                '_'
            }
        })
        .collect();
    if clean.is_empty() {
        "variant".into()
    } else {
        clean
    }
}
