//! Settings tab. Groups of numbers apply on Enter. Opacity and the field image apply immediately.

use macroquad::prelude::*;

use crate::tuning::{format_num, knob_at, FieldArt, Knob, Tuning, KNOB_COUNT};

#[derive(Clone, Copy)]
pub struct UiRect {
    pub x: f32,
    pub y: f32,
    pub w: f32,
    pub h: f32,
}

impl UiRect {
    fn contains(self, x: f32, y: f32) -> bool {
        x >= self.x && x <= self.x + self.w && y >= self.y && y <= self.y + self.h
    }
}

const ZERO: UiRect = UiRect {
    x: 0.0,
    y: 0.0,
    w: 0.0,
    h: 0.0,
};

enum Slot {
    Header(&'static str),
    Knob(Knob),
    Opacity,
    FieldPick,
    ImagePath,
    Reset,
}

const LEFT: &[Slot] = &[
    Slot::Header("MCL"),
    Slot::Knob(Knob::XyNoise),
    Slot::Knob(Knob::GaussianFactor),
    Slot::Knob(Knob::GaussianStdev),
    Slot::Knob(Knob::GaussianFloor),
    Slot::Knob(Knob::WallLower),
    Slot::Knob(Knob::WallUpper),
    Slot::Header("Simulator"),
    Slot::Knob(Knob::LinearSpeed),
    Slot::Knob(Knob::TurnSpeed),
    Slot::Knob(Knob::SensorPeriod),
    Slot::Header("Robot dimensions"),
    Slot::Knob(Knob::BodyLength),
    Slot::Knob(Knob::BodyWidth),
    Slot::Knob(Knob::TrackingForward),
    Slot::Header("Robot image"),
    Slot::ImagePath,
    Slot::Knob(Knob::ImageWidth),
    Slot::Knob(Knob::ImageOffsetX),
    Slot::Knob(Knob::ImageOffsetY),
    Slot::Knob(Knob::ImageRotation),
    Slot::Knob(Knob::ImageOpacity),
    Slot::Opacity,
    Slot::FieldPick,
    Slot::Reset,
];

const RIGHT: &[Slot] = &[
    Slot::Header("Simulated distance sensors"),
    Slot::Knob(Knob::CloseRange),
    Slot::Knob(Knob::MaxRange),
    Slot::Knob(Knob::CloseClean),
    Slot::Knob(Knob::FarClean),
    Slot::Knob(Knob::FlickerWidth),
    Slot::Knob(Knob::FarOuter),
    Slot::Knob(Knob::FlickerNoise),
    Slot::Knob(Knob::BaseNoise),
    Slot::Knob(Knob::FlickerDrop),
    Slot::Header("Playback distance offsets"),
    Slot::Knob(Knob::OffsetLeft),
    Slot::Knob(Knob::OffsetFront),
    Slot::Knob(Knob::OffsetRight),
    Slot::Knob(Knob::OffsetBack),
    Slot::Header("Sensor mounts"),
    Slot::Knob(Knob::MountLeftX),
    Slot::Knob(Knob::MountLeftY),
    Slot::Knob(Knob::MountLeftH),
    Slot::Knob(Knob::MountFrontX),
    Slot::Knob(Knob::MountFrontY),
    Slot::Knob(Knob::MountFrontH),
    Slot::Knob(Knob::MountRightX),
    Slot::Knob(Knob::MountRightY),
    Slot::Knob(Knob::MountRightH),
    Slot::Knob(Knob::MountBackX),
    Slot::Knob(Knob::MountBackY),
    Slot::Knob(Knob::MountBackH),
];

fn slot_height(slot: &Slot) -> f32 {
    match slot {
        Slot::Header(_) => 30.0,
        Slot::Knob(_) => 34.0,
        Slot::Opacity => 46.0,
        Slot::FieldPick => 40.0,
        Slot::ImagePath => 40.0,
        Slot::Reset => 40.0,
    }
}

pub struct SettingsLayout {
    pub knobs: Vec<UiRect>,
    pub opacity: UiRect,
    pub skills: UiRect,
    pub match_field: UiRect,
    pub reset: UiRect,
    pub image_path: UiRect,
    pub max_scroll: f32,
}

pub struct SettingsForm {
    pub texts: Vec<String>,
    pub focus: Option<usize>,
    pub error: String,
    pub scroll: f32,
    pub dragging_opacity: bool,
    pub path_text: String,
    pub path_focus: bool,
}

impl SettingsForm {
    pub fn new(tuning: &Tuning, image_path: &str) -> Self {
        let mut form = Self {
            texts: vec![String::new(); KNOB_COUNT],
            focus: None,
            error: String::new(),
            scroll: 0.0,
            dragging_opacity: false,
            path_text: image_path.to_string(),
            path_focus: false,
        };
        form.sync(tuning);
        form
    }

    pub fn sync(&mut self, tuning: &Tuning) {
        for index in 0..KNOB_COUNT {
            if self.focus == Some(index) {
                continue;
            }
            self.texts[index] = format_num(tuning.get(knob_at(index)));
        }
    }

    pub fn type_keys(&mut self, tuning: &mut Tuning) {
        if self.path_focus {
            self.type_path();
            return;
        }
        if is_key_pressed(KeyCode::Escape) {
            self.focus = None;
            self.sync(tuning);
            return;
        }
        if is_key_pressed(KeyCode::Enter) || is_key_pressed(KeyCode::KpEnter) {
            self.commit(tuning);
            self.focus = None;
            return;
        }
        if is_key_pressed(KeyCode::Backspace) || is_key_pressed(KeyCode::Delete) {
            if let Some(text) = self.focused_text() {
                text.pop();
            }
        }
        while let Some(ch) = get_char_pressed() {
            if ch.is_ascii_digit() || ch == '.' || ch == '-' {
                if let Some(text) = self.focused_text() {
                    if text.len() < 12 {
                        text.push(ch);
                    }
                }
            }
        }
    }

    pub fn commit(&mut self, tuning: &mut Tuning) {
        let Some(index) = self.focus else {
            return;
        };
        let label = knob_at(index).label();
        match self.texts[index].parse::<f64>() {
            Ok(value) if value.is_finite() => {
                tuning.set(knob_at(index), value);
                self.texts[index] = format_num(tuning.get(knob_at(index)));
                self.error.clear();
            }
            _ => {
                self.texts[index] = format_num(tuning.get(knob_at(index)));
                self.error = format!("{label} needs a number");
            }
        }
    }

    pub fn handle_press(&mut self, tuning: &mut Tuning, x: f32, y: f32, layout: &SettingsLayout) {
        if layout.reset.contains(x, y) {
            self.commit(tuning);
            let image_width = tuning.image_width;
            let image_offset_x = tuning.image_offset_x;
            let image_offset_y = tuning.image_offset_y;
            let image_rotation = tuning.image_rotation;
            let image_opacity = tuning.image_opacity;
            let show_odom = tuning.show_odom;
            let show_mcl = tuning.show_mcl;
            *tuning = Tuning::robot();
            tuning.image_width = image_width;
            tuning.image_offset_x = image_offset_x;
            tuning.image_offset_y = image_offset_y;
            tuning.image_rotation = image_rotation;
            tuning.image_opacity = image_opacity;
            tuning.show_odom = show_odom;
            tuning.show_mcl = show_mcl;
            self.focus = None;
            self.path_focus = false;
            self.error.clear();
            self.sync(tuning);
            return;
        }
        if layout.image_path.contains(x, y) {
            self.commit(tuning);
            self.focus = None;
            self.path_focus = true;
            return;
        }
        if layout.opacity.contains(x, y) {
            self.commit(tuning);
            self.focus = None;
            self.path_focus = false;
            tuning.field_opacity = opacity_at(x, layout.opacity);
            self.dragging_opacity = true;
            return;
        }
        if layout.match_field.contains(x, y) {
            self.commit(tuning);
            self.focus = None;
            self.path_focus = false;
            tuning.field = FieldArt::Match;
            return;
        }
        if layout.skills.contains(x, y) {
            self.commit(tuning);
            self.focus = None;
            self.path_focus = false;
            tuning.field = FieldArt::Skills;
            return;
        }
        if let Some(index) = layout
            .knobs
            .iter()
            .position(|rect| rect.w > 0.0 && rect.contains(x, y))
        {
            if self.focus != Some(index) {
                self.commit(tuning);
                self.focus = Some(index);
            }
            self.path_focus = false;
            return;
        }
        self.commit(tuning);
        self.focus = None;
        self.path_focus = false;
    }

    fn type_path(&mut self) {
        if is_key_pressed(KeyCode::Escape)
            || is_key_pressed(KeyCode::Enter)
            || is_key_pressed(KeyCode::KpEnter)
        {
            self.path_focus = false;
            return;
        }
        if is_key_pressed(KeyCode::Backspace) || is_key_pressed(KeyCode::Delete) {
            self.path_text.pop();
        }
        while let Some(ch) = get_char_pressed() {
            if !ch.is_control() && self.path_text.len() < 240 {
                self.path_text.push(ch);
            }
        }
    }

    pub fn drag_opacity(&mut self, tuning: &mut Tuning, x: f32, layout: &SettingsLayout) {
        tuning.field_opacity = opacity_at(x, layout.opacity);
    }

    fn focused_text(&mut self) -> Option<&mut String> {
        let index = self.focus?;
        self.texts.get_mut(index)
    }
}

fn opacity_at(x: f32, track: UiRect) -> f32 {
    if track.w <= 1.0 {
        return 0.0;
    }
    ((x - track.x) / track.w).clamp(0.0, 1.0)
}

pub fn layout(scroll: f32, top: f32) -> SettingsLayout {
    let margin = 20.0;
    let gap = 28.0;
    let col_w = (screen_width() - margin * 2.0 - gap) / 2.0;
    let mut laid = SettingsLayout {
        knobs: vec![ZERO; KNOB_COUNT],
        opacity: ZERO,
        skills: ZERO,
        match_field: ZERO,
        reset: ZERO,
        image_path: ZERO,
        max_scroll: 0.0,
    };
    let left_h = place(&mut laid, LEFT, margin, top - scroll, col_w);
    let right_h = place(&mut laid, RIGHT, margin + col_w + gap, top - scroll, col_w);
    let content = left_h.max(right_h);
    let visible = (screen_height() - top - 28.0).max(1.0);
    laid.max_scroll = (content - visible).max(0.0);
    laid
}

fn place(laid: &mut SettingsLayout, slots: &[Slot], x: f32, mut y: f32, col_w: f32) -> f32 {
    let start = y;
    for slot in slots {
        match slot {
            Slot::Header(_) => {}
            Slot::Knob(knob) => {
                laid.knobs[*knob as usize] = UiRect {
                    x: x + col_w - 124.0,
                    y,
                    w: 116.0,
                    h: 26.0,
                };
            }
            Slot::Opacity => {
                laid.opacity = UiRect {
                    x: x + 8.0,
                    y: y + 20.0,
                    w: col_w - 16.0,
                    h: 14.0,
                };
            }
            Slot::FieldPick => {
                laid.match_field = UiRect {
                    x,
                    y: y + 4.0,
                    w: 88.0,
                    h: 28.0,
                };
                laid.skills = UiRect {
                    x: x + 96.0,
                    y: y + 4.0,
                    w: 88.0,
                    h: 28.0,
                };
            }
            Slot::ImagePath => {
                laid.image_path = UiRect {
                    x: x + 88.0,
                    y: y + 4.0,
                    w: (col_w - 96.0).max(80.0),
                    h: 28.0,
                };
            }
            Slot::Reset => {
                laid.reset = UiRect {
                    x,
                    y: y + 4.0,
                    w: 210.0,
                    h: 28.0,
                };
            }
        }
        y += slot_height(slot);
    }
    y - start
}

pub fn draw(
    form: &SettingsForm,
    tuning: &Tuning,
    laid: &SettingsLayout,
    top: f32,
    image_ready: bool,
) {
    let margin = 20.0;
    let gap = 28.0;
    let col_w = (screen_width() - margin * 2.0 - gap) / 2.0;
    draw_column(
        form,
        tuning,
        laid,
        LEFT,
        margin,
        top - form.scroll,
        col_w,
        image_ready,
    );
    draw_column(
        form,
        tuning,
        laid,
        RIGHT,
        margin + col_w + gap,
        top - form.scroll,
        col_w,
        image_ready,
    );
    let note = if form.error.is_empty() {
        "Enter applies the focused number. Escape cancels it.".to_string()
    } else {
        form.error.clone()
    };
    let color = if form.error.is_empty() {
        Color::from_rgba(170, 176, 184, 255)
    } else {
        Color::from_rgba(255, 140, 120, 255)
    };
    draw_text(&note, 20.0, screen_height() - 14.0, 18.0, color);
}

fn draw_column(
    form: &SettingsForm,
    tuning: &Tuning,
    laid: &SettingsLayout,
    slots: &[Slot],
    x: f32,
    mut y: f32,
    col_w: f32,
    image_ready: bool,
) {
    for slot in slots {
        match slot {
            Slot::Header(title) => {
                draw_text(
                    title,
                    x,
                    y + 20.0,
                    20.0,
                    Color::from_rgba(150, 196, 255, 255),
                );
            }
            Slot::Knob(knob) => {
                let index = *knob as usize;
                draw_text(
                    knob.label(),
                    x,
                    y + 18.0,
                    16.0,
                    Color::from_rgba(210, 214, 220, 255),
                );
                draw_box(
                    &laid.knobs[index],
                    &form.texts[index],
                    form.focus == Some(index),
                );
            }
            Slot::Opacity => {
                let percent = (tuning.field_opacity * 100.0).round() as i32;
                draw_text(
                    &format!("Field image opacity  {percent}%"),
                    x,
                    y + 16.0,
                    16.0,
                    Color::from_rgba(210, 214, 220, 255),
                );
                draw_rectangle(
                    laid.opacity.x,
                    laid.opacity.y,
                    laid.opacity.w,
                    laid.opacity.h,
                    Color::from_rgba(36, 42, 52, 255),
                );
                draw_rectangle(
                    laid.opacity.x,
                    laid.opacity.y,
                    laid.opacity.w * tuning.field_opacity,
                    laid.opacity.h,
                    Color::from_rgba(32, 112, 224, 255),
                );
                draw_rectangle_lines(
                    laid.opacity.x,
                    laid.opacity.y,
                    laid.opacity.w,
                    laid.opacity.h,
                    1.0,
                    Color::from_rgba(170, 200, 230, 255),
                );
                if !image_ready {
                    draw_text(
                        "field image failed to load",
                        x + col_w - 220.0,
                        y + 16.0,
                        16.0,
                        Color::from_rgba(255, 140, 120, 255),
                    );
                }
            }
            Slot::FieldPick => {
                draw_choice(&laid.match_field, "Match", tuning.field == FieldArt::Match);
                draw_choice(&laid.skills, "Skills", tuning.field == FieldArt::Skills);
            }
            Slot::ImagePath => {
                draw_text(
                    "Image",
                    x,
                    y + 24.0,
                    16.0,
                    Color::from_rgba(210, 214, 220, 255),
                );
                draw_box(&laid.image_path, &form.path_text, form.path_focus);
            }
            Slot::Reset => {
                draw_choice(&laid.reset, "Reset to robot", false);
            }
        }
        y += slot_height(slot);
    }
}

fn draw_box(rect: &UiRect, text: &str, focused: bool) {
    draw_rectangle(
        rect.x,
        rect.y,
        rect.w,
        rect.h,
        Color::from_rgba(24, 28, 34, 255),
    );
    draw_rectangle_lines(
        rect.x,
        rect.y,
        rect.w,
        rect.h,
        if focused { 2.0 } else { 1.0 },
        if focused {
            Color::from_rgba(120, 180, 255, 255)
        } else {
            Color::from_rgba(90, 100, 114, 255)
        },
    );
    let mut shown = String::from(text);
    if focused && get_time().fract() < 0.5 {
        shown.push('_');
    }
    draw_text(&shown, rect.x + 8.0, rect.y + 18.0, 16.0, WHITE);
}

fn draw_choice(rect: &UiRect, label: &str, selected: bool) {
    draw_rectangle(
        rect.x,
        rect.y,
        rect.w,
        rect.h,
        if selected {
            Color::from_rgba(32, 112, 224, 255)
        } else {
            Color::from_rgba(36, 42, 52, 255)
        },
    );
    draw_rectangle_lines(
        rect.x,
        rect.y,
        rect.w,
        rect.h,
        1.0,
        Color::from_rgba(170, 200, 230, 255),
    );
    let dimensions = measure_text(label, None, 16, 1.0);
    draw_text(
        label,
        rect.x + (rect.w - dimensions.width) * 0.5,
        rect.y + rect.h * 0.5 + dimensions.offset_y - dimensions.height * 0.5,
        16.0,
        WHITE,
    );
}
