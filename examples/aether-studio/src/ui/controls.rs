//! Controls that egui lacks, all of the same height and look.

use eframe::egui::{
    self, Align2, Color32, CornerRadius, CursorIcon, FontId, Pos2, Rect, Response, Sense, Stroke,
    StrokeKind, Vec2,
};

use crate::ui::theme::{CONTROL_H, StudioTheme, font};

fn text_width(ui: &egui::Ui, text: &str) -> f32 {
    let font = FontId::proportional(font::TEXT);
    let galley = ui
        .painter()
        .layout_no_wrap(text.to_owned(), font, Color32::WHITE);
    galley.size().x
}

/// Whether [`segmented`] has room for these names.
pub(crate) fn segments_fit(ui: &egui::Ui, names: &[&str], width: f32) -> bool {
    let all: f32 = names.iter().map(|n| text_width(ui, n) + 10.0).sum();
    all + 4.0 <= width
}

/// Where to break the choices so that they fit in two rows, as even as they can be.
pub(crate) fn two_rows(ui: &egui::Ui, names: &[&str], width: f32) -> Option<usize> {
    let half = names.len() as f32 / 2.0;
    (1..names.len())
        .filter(|k| segments_fit(ui, &names[..*k], width) && segments_fit(ui, &names[*k..], width))
        .min_by(|a, b| {
            (*a as f32 - half)
                .abs()
                .total_cmp(&(*b as f32 - half).abs())
        })
}

/// A few choices side by side in one track, of which one is taken. Returns a newly clicked one.
pub(crate) fn segmented(
    ui: &mut egui::Ui,
    theme: &StudioTheme,
    names: &[&str],
    taken: usize,
    width: f32,
) -> Option<usize> {
    let (track, whole) = ui.allocate_exact_size(Vec2::new(width, CONTROL_H), Sense::hover());
    ui.painter().rect(
        track,
        CornerRadius::same(6),
        theme.control_fill,
        Stroke::new(1.0, theme.control_border),
        StrokeKind::Inside,
    );
    // All equally wide, or as their names need it if one of them is too long for that.
    let room = width - 4.0;
    let equal = room / names.len() as f32;
    let texts: Vec<f32> = names.iter().map(|n| text_width(ui, n)).collect();
    let rest = ((room - texts.iter().sum::<f32>()) / names.len() as f32).max(0.0);
    let widths: Vec<f32> = if texts.iter().all(|t| t + 8.0 <= equal) {
        vec![equal; names.len()]
    } else {
        texts.iter().map(|t| t + rest).collect()
    };
    let mut left = track.left() + 2.0;
    let mut clicked = None;
    for (i, name) in names.iter().enumerate() {
        let min = Pos2::new(left, track.top() + 2.0);
        let rect = Rect::from_min_size(min, Vec2::new(widths[i], CONTROL_H - 4.0));
        left += widths[i];
        let r = ui.interact(rect, whole.id.with(i), Sense::click());
        let on = i == taken;
        let (fill, ink) = match (on, r.hovered()) {
            (true, _) => (theme.accent, theme.accent_ink),
            (_, true) => (theme.control_hover_fill, theme.text),
            _ => (Color32::TRANSPARENT, theme.muted),
        };
        ui.painter().rect_filled(rect, CornerRadius::same(4), fill);
        let clip = ui.painter().with_clip_rect(rect.intersect(ui.clip_rect()));
        clip.text(
            rect.center(),
            Align2::CENTER_CENTER,
            name,
            FontId::proportional(font::TEXT),
            ink,
        );
        r.widget_info(|| egui::WidgetInfo::selected(egui::Role::Button, true, on, *name));
        if r.on_hover_cursor(CursorIcon::PointingHand).clicked() && !on {
            clicked = Some(i);
        }
    }
    clicked
}

/// An on/off switch.
pub(crate) fn switch(ui: &mut egui::Ui, theme: &StudioTheme, on: bool) -> Response {
    let (area, r) = ui.allocate_exact_size(Vec2::new(36.0, CONTROL_H), Sense::click());
    let track = Rect::from_center_size(area.center(), Vec2::new(34.0, 18.0));
    let (fill, line, knob) = if on {
        (theme.accent, theme.accent, theme.accent_ink)
    } else {
        (theme.control_fill, theme.control_border, theme.muted)
    };
    let line = if r.hovered() { theme.border_hi } else { line };
    ui.painter().rect(
        track,
        CornerRadius::same(9),
        fill,
        Stroke::new(1.0, line),
        StrokeKind::Inside,
    );
    let x = if on {
        track.right() - 9.0
    } else {
        track.left() + 9.0
    };
    let middle = Pos2::new(x, track.center().y);
    ui.painter().circle_filled(middle, 6.0, knob);
    r.widget_info(|| egui::WidgetInfo::selected(egui::Role::CheckBox, true, on, ""));
    r.on_hover_cursor(CursorIcon::PointingHand)
}

/// A button of a dialog's last row. There is only one `main` button, the one Enter stands for.
pub(crate) fn dialog_button(
    ui: &mut egui::Ui,
    theme: &StudioTheme,
    label: &str,
    main: bool,
    width: f32,
) -> Response {
    let (fill, line, ink) = if main {
        (theme.accent, theme.accent, theme.accent_ink)
    } else {
        (theme.control_fill, theme.control_border, theme.text)
    };
    let text = egui::RichText::new(label).size(font::TEXT).color(ink);
    let text = if main { text.strong() } else { text };
    ui.add_sized(
        Vec2::new(width, 30.0),
        egui::Button::new(text)
            .fill(fill)
            .stroke(Stroke::new(1.0, line))
            .corner_radius(CornerRadius::same(6)),
    )
    .on_hover_cursor(CursorIcon::PointingHand)
}

/// A line of a menu: the name at the left and its keys at the right.
pub(crate) fn menu_row(ui: &mut egui::Ui, theme: &StudioTheme, label: &str, keys: &str) -> bool {
    let size = Vec2::new(ui.available_width(), CONTROL_H);
    let (rect, r) = ui.allocate_exact_size(size, Sense::click());
    if r.hovered() {
        ui.painter()
            .rect_filled(rect, CornerRadius::same(5), theme.control_hover_fill);
    }
    let y = rect.center().y;
    ui.painter().text(
        Pos2::new(rect.left() + 10.0, y),
        Align2::LEFT_CENTER,
        label,
        FontId::proportional(font::TEXT),
        theme.text,
    );
    ui.painter().text(
        Pos2::new(rect.right() - 10.0, y),
        Align2::RIGHT_CENTER,
        keys,
        FontId::proportional(font::SMALL),
        theme.muted,
    );
    r.widget_info(|| egui::WidgetInfo::labeled(egui::Role::Button, true, label));
    r.on_hover_cursor(CursorIcon::PointingHand).clicked()
}

/// Places `n` buttons of the same width in a row. Names are centred, and cut rather than wrapped.
pub(crate) fn button_row<R>(
    ui: &mut egui::Ui,
    n: usize,
    add: impl FnOnce(&mut [egui::Ui]) -> R,
) -> R {
    let gap = ui.spacing().item_spacing.x.min(4.0);
    let start = ui.cursor().min;
    let all = ui.available_width();
    let w = ((all - gap * (n as f32 - 1.0)) / n as f32).max(1.0);
    let bottom = ui.max_rect().bottom().max(start.y + CONTROL_H);
    let mut cells: Vec<egui::Ui> = (0..n)
        .map(|i| {
            let x = start.x + (w + gap) * i as f32;
            let rect = Rect::from_min_max(Pos2::new(x, start.y), Pos2::new(x + w, bottom));
            let layout = egui::Layout::top_down_justified(egui::Align::Center);
            let mut cell = ui.new_child(egui::UiBuilder::new().max_rect(rect).layout(layout));
            cell.set_width(w);
            cell.spacing_mut().button_padding.x = 4.0;
            cell.style_mut().wrap_mode = Some(egui::TextWrapMode::Truncate);
            cell
        })
        .collect();
    let result = add(&mut cells);
    let high = (cells.iter().map(|c| c.min_rect().height())).fold(0.0, f32::max);
    ui.allocate_rect(
        Rect::from_min_size(start, Vec2::new(all, high)),
        Sense::hover(),
    );
    result
}
