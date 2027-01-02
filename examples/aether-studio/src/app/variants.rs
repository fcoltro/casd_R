//! The variants of a design and their files.

use crate::app::state::StudioApp;

impl StudioApp {
    /// Activates a named Design Configuration from the Part Family Table, applying its `fx`
    /// formula overrides & feature suppression matrix, rebuilding, and refreshing the 3D scene.
    pub fn activate_configuration(&mut self, cfg_id: u64) {
        match self
            .eng
            .configs
            .apply_to_workspace(cfg_id, &mut self.doc, &mut self.eng.formulas)
        {
            Ok((_, err)) => {
                self.sync_doc_changed();
                self.set_toast(self.eng.configs.last_status.clone(), err > 0);
            }
            Err(e) => self.set_toast(e, true),
        }
    }

    /// Evaluates every configuration in the Part Family Table so mass, volume, and build health
    /// can be compared side-by-side, restoring the active variant afterward.
    pub fn evaluate_all_configurations(&mut self) {
        match self
            .eng
            .configs
            .evaluate_all(&mut self.doc, &mut self.eng.formulas)
        {
            Ok(msg) => {
                self.sync_doc_changed();
                self.set_toast(msg, false);
            }
            Err(e) => self.set_toast(e, true),
        }
    }

    /// Exports the Design Configurations / Part Family Table to a spreadsheet CSV file.
    pub fn export_design_table_csv_dialog(&mut self) {
        let csv = self
            .eng
            .configs
            .export_csv(&self.eng.formulas, &self.doc.features);
        if let Some(path) = rfd::FileDialog::new()
            .set_file_name("aether_design_table.csv")
            .add_filter("Design Table CSV (.csv)", &["csv"])
            .save_file()
        {
            match crate::app::recovery::write_whole(&path, csv.as_bytes()) {
                Ok(()) => self.set_toast(
                    format!("Exported Design Table CSV to {}", path.display()),
                    false,
                ),
                Err(e) => self.set_toast(format!("Failed exporting Design Table CSV: {e}"), true),
            }
        }
    }

    /// Imports Part Family configurations from a spreadsheet CSV file and refreshes the active variant.
    pub fn import_design_table_csv_dialog(&mut self) {
        if let Some(path) = rfd::FileDialog::new()
            .add_filter("Design Table CSV (.csv)", &["csv"])
            .pick_file()
        {
            match std::fs::read_to_string(&path) {
                Ok(text) => match self.eng.configs.import_csv(&text) {
                    Ok(n) => {
                        self.set_toast(
                            format!("Imported {n} configuration(s) from {}", path.display()),
                            false,
                        );
                    }
                    Err(e) => self.set_toast(e, true),
                },
                Err(e) => self.set_toast(format!("Failed reading CSV: {e}"), true),
            }
        }
    }

    /// Batch exports every variant in the Design Table as STEP AP242 or Binary STL into a chosen folder.
    pub fn batch_export_configs_dialog(
        &mut self,
        fmt: crate::parameters::variants::BatchExportFormat,
    ) {
        if let Some(dir) = rfd::FileDialog::new()
            .set_title(format!("Select Folder for Batch {} Export", fmt.label()))
            .pick_folder()
        {
            match self.eng.configs.batch_export_to_dir(
                &dir,
                fmt,
                &mut self.doc,
                &mut self.eng.formulas,
            ) {
                Ok((n, _)) => {
                    self.sync_doc_changed();
                    self.set_toast(
                        format!(
                            "Batch exported {n} {} file(s) to {}",
                            fmt.label(),
                            dir.display()
                        ),
                        n == 0,
                    );
                }
                Err(e) => self.set_toast(e, true),
            }
        }
    }
}
