use std::fs;
use std::path::Path;
use std::sync::Arc;

use egui::style::{HandleShape, Selection, WidgetVisuals, Widgets};
use egui::{Color32, CornerRadius, FontData, FontDefinitions, FontFamily, FontId, Shadow, Stroke, TextStyle};
use serde::{Deserialize, Serialize};

/// Flat UI color & geometry theme loaded from `assets/themes/*.json`.
///
/// Strictly flat aesthetics: no gradients, no drop shadows, crisp 1px borders.
#[derive(Debug, Clone, PartialEq, Deserialize, Serialize)]
pub struct UiTheme {
    pub name: String,
    pub bg: String,
    pub surface: String,
    pub surface_2: String,
    pub surface_hover: String,
    pub border: String,
    pub border_soft: String,
    pub fg: String,
    pub fg_dim: String,
    pub needle: String,
    pub accent: String,
    pub orange: String,
    pub green: String,
    pub red: String,
    pub pink: String,
    #[serde(default)]
    pub border_radius: f32,
    #[serde(default)]
    pub use_metric: bool,
}

impl Default for UiTheme {
    fn default() -> Self {
        Self::default_classic_black()
    }
}

const MAX_THEME_JSON_BYTES: usize = 512 * 1024;

#[inline]
fn is_valid_hex_color(hex: &str) -> bool {
    let raw = hex.trim().strip_prefix('#').unwrap_or(hex.trim());
    (raw.len() == 6 || raw.len() == 8) && raw.bytes().all(|b| b.is_ascii_hexdigit())
}

impl UiTheme {
    /// Validates theme metadata, geometry bounds, and hex color syntax.
    pub fn validate(&self) -> Result<(), String> {
        if self.name.trim().is_empty() {
            return Err("Theme name cannot be empty".into());
        }
        if !self.border_radius.is_finite() || !(0.0..=32.0).contains(&self.border_radius) {
            return Err("Theme border_radius must be finite and in [0.0, 32.0]".into());
        }
        for (field, val) in [
            ("bg", &self.bg),
            ("surface", &self.surface),
            ("surface_2", &self.surface_2),
            ("surface_hover", &self.surface_hover),
            ("border", &self.border),
            ("border_soft", &self.border_soft),
            ("fg", &self.fg),
            ("fg_dim", &self.fg_dim),
            ("needle", &self.needle),
            ("accent", &self.accent),
            ("orange", &self.orange),
            ("green", &self.green),
            ("red", &self.red),
            ("pink", &self.pink),
        ] {
            if !is_valid_hex_color(val) {
                return Err(format!("Invalid hex color for theme field '{field}': '{val}'"));
            }
        }
        Ok(())
    }

    /// Parses and validates a single `UiTheme` JSON string.
    pub fn from_json_str(json: &str) -> Result<Self, String> {
        if json.len() > MAX_THEME_JSON_BYTES {
            return Err(format!(
                "Theme JSON payload too large ({} bytes > max {MAX_THEME_JSON_BYTES})",
                json.len()
            ));
        }
        let theme = serde_json::from_str::<Self>(json)
            .map_err(|e| format!("Theme JSON parse error: {e}"))?;
        theme.validate()?;
        Ok(theme)
    }

    /// Loads all valid `.json` theme files from `dir`, sorted with `CLASSIC BLACK` first.
    /// Falls back to built-in themes if the directory is missing or contains no valid themes.
    pub fn load_all_from_dir(dir: &Path) -> Vec<Self> {
        let mut themes = Vec::new();
        if let Ok(entries) = fs::read_dir(dir) {
            for entry in entries.flatten() {
                let path = entry.path();
                if path
                    .file_name()
                    .and_then(|n| n.to_str())
                    .is_some_and(|n| n.starts_with('.'))
                {
                    continue;
                }
                let Ok(meta) = fs::symlink_metadata(&path) else {
                    continue;
                };
                if meta.file_type().is_symlink()
                    || !meta.file_type().is_file()
                    || meta.len() > MAX_THEME_JSON_BYTES as u64
                {
                    continue;
                }
                if path
                    .extension()
                    .and_then(|e| e.to_str())
                    .is_some_and(|e| e.eq_ignore_ascii_case("json"))
                    && let Ok(raw) = fs::read_to_string(&path)
                    && let Ok(theme) = Self::from_json_str(&raw)
                {
                    themes.push(theme);
                }
            }
        }

        if themes.is_empty() {
            themes = Self::builtin_themes();
        }

        themes.sort_by(|a, b| {
            let a_classic = a.name.eq_ignore_ascii_case("CLASSIC BLACK");
            let b_classic = b.name.eq_ignore_ascii_case("CLASSIC BLACK");
            match (a_classic, b_classic) {
                (true, false) => std::cmp::Ordering::Less,
                (false, true) => std::cmp::Ordering::Greater,
                _ => a.name.cmp(&b.name),
            }
        });
        themes
    }

    /// Returns the 5 built-in themes matching `assets/themes/*.json`.
    pub fn builtin_themes() -> Vec<Self> {
        vec![
            Self::default_classic_black(),
            Self::default_classic_metric(),
            Self::default_flat_dark(),
            Self::default_flat_amber(),
            Self::default_flat_emerald(),
        ]
    }

    pub fn default_classic_black() -> Self {
        Self {
            name: "CLASSIC BLACK".to_owned(),
            bg: "#000000".to_owned(),
            surface: "#000000".to_owned(),
            surface_2: "#0E0E0E".to_owned(),
            surface_hover: "#1A1A1A".to_owned(),
            border: "#FFFFFF".to_owned(),
            border_soft: "#3A3A3A".to_owned(),
            fg: "#FFFFFF".to_owned(),
            fg_dim: "#8A8A8A".to_owned(),
            needle: "#E53935".to_owned(),
            accent: "#4FC3F7".to_owned(),
            orange: "#FF9800".to_owned(),
            green: "#66BB6A".to_owned(),
            red: "#E53935".to_owned(),
            pink: "#EB7AB0".to_owned(),
            border_radius: 0.0,
            use_metric: false,
        }
    }

    pub fn default_classic_metric() -> Self {
        Self {
            name: "CLASSIC METRIC".to_owned(),
            use_metric: true,
            ..Self::default_classic_black()
        }
    }

    pub fn default_flat_dark() -> Self {
        Self {
            name: "FLAT DARK SLATE".to_owned(),
            bg: "#161920".to_owned(),
            surface: "#1D212A".to_owned(),
            surface_2: "#242934".to_owned(),
            surface_hover: "#2D3342".to_owned(),
            border: "#3A4254".to_owned(),
            border_soft: "#2A303D".to_owned(),
            fg: "#E5E9F0".to_owned(),
            fg_dim: "#8B95A8".to_owned(),
            needle: "#D96B6B".to_owned(),
            accent: "#6EB5E5".to_owned(),
            orange: "#D99B52".to_owned(),
            green: "#58B88A".to_owned(),
            red: "#D96B6B".to_owned(),
            pink: "#EB7AB0".to_owned(),
            border_radius: 4.0,
            use_metric: false,
        }
    }

    pub fn default_flat_amber() -> Self {
        Self {
            name: "FLAT AMBER".to_owned(),
            bg: "#0D0A06".to_owned(),
            surface: "#16120C".to_owned(),
            surface_2: "#211B12".to_owned(),
            surface_hover: "#2D2418".to_owned(),
            border: "#D99B52".to_owned(),
            border_soft: "#3D2E1B".to_owned(),
            fg: "#F7E6C4".to_owned(),
            fg_dim: "#9E8358".to_owned(),
            needle: "#FF5722".to_owned(),
            accent: "#FFD54F".to_owned(),
            orange: "#FF9800".to_owned(),
            green: "#AED581".to_owned(),
            red: "#FF5722".to_owned(),
            pink: "#EB7AB0".to_owned(),
            border_radius: 0.0,
            use_metric: false,
        }
    }

    pub fn default_flat_emerald() -> Self {
        Self {
            name: "FLAT EMERALD".to_owned(),
            bg: "#070E0A".to_owned(),
            surface: "#0F1712".to_owned(),
            surface_2: "#16231B".to_owned(),
            surface_hover: "#1F3025".to_owned(),
            border: "#58B88A".to_owned(),
            border_soft: "#1D382A".to_owned(),
            fg: "#D9F5E6".to_owned(),
            fg_dim: "#5E8F75".to_owned(),
            needle: "#EF5350".to_owned(),
            accent: "#4DD0E1".to_owned(),
            orange: "#FFCA28".to_owned(),
            green: "#58B88A".to_owned(),
            red: "#EF5350".to_owned(),
            pink: "#EB7AB0".to_owned(),
            border_radius: 0.0,
            use_metric: false,
        }
    }

    #[inline]
    pub fn bg_color(&self) -> Color32 {
        parse_hex_color(&self.bg, Color32::BLACK)
    }

    #[inline]
    pub fn surface_color(&self) -> Color32 {
        parse_hex_color(&self.surface, Color32::BLACK)
    }

    #[inline]
    pub fn surface2_color(&self) -> Color32 {
        parse_hex_color(&self.surface_2, Color32::from_gray(14))
    }

    #[inline]
    pub fn surface_hover_color(&self) -> Color32 {
        parse_hex_color(&self.surface_hover, Color32::from_gray(26))
    }

    #[inline]
    pub fn border_color(&self) -> Color32 {
        parse_hex_color(&self.border, Color32::WHITE)
    }

    #[inline]
    pub fn border_soft_color(&self) -> Color32 {
        parse_hex_color(&self.border_soft, Color32::from_gray(58))
    }

    #[inline]
    pub fn fg_color(&self) -> Color32 {
        parse_hex_color(&self.fg, Color32::WHITE)
    }

    #[inline]
    pub fn fg_dim_color(&self) -> Color32 {
        parse_hex_color(&self.fg_dim, Color32::from_gray(138))
    }

    #[inline]
    pub fn needle_color(&self) -> Color32 {
        parse_hex_color(&self.needle, Color32::from_rgb(229, 57, 53))
    }

    #[inline]
    pub fn accent_color(&self) -> Color32 {
        parse_hex_color(&self.accent, Color32::from_rgb(79, 195, 247))
    }

    #[inline]
    pub fn orange_color(&self) -> Color32 {
        parse_hex_color(&self.orange, Color32::from_rgb(255, 152, 0))
    }

    #[inline]
    pub fn green_color(&self) -> Color32 {
        parse_hex_color(&self.green, Color32::from_rgb(102, 187, 106))
    }

    #[inline]
    pub fn red_color(&self) -> Color32 {
        parse_hex_color(&self.red, Color32::from_rgb(229, 57, 53))
    }

    #[inline]
    pub fn pink_color(&self) -> Color32 {
        parse_hex_color(&self.pink, Color32::from_rgb(235, 122, 176))
    }

    #[inline]
    pub fn rounding(&self) -> CornerRadius {
        let r = if self.border_radius.is_finite() {
            self.border_radius.clamp(0.0, 24.0).round() as u8
        } else {
            0
        };
        CornerRadius::same(r)
    }

    /// Subtle crisp rounding for compact pills/badges: `0px` on sharp themes, `2px` on rounded themes.
    #[inline]
    pub fn pill_rounding(&self) -> CornerRadius {
        if !self.border_radius.is_finite() || self.border_radius <= 0.5 {
            CornerRadius::ZERO
        } else {
            CornerRadius::same((self.border_radius * 0.5).clamp(1.0, 4.0).round() as u8)
        }
    }

    /// Secondary text color guaranteed to maintain >= 4.5:1 WCAG contrast on `surface_2`
    /// across all themes (for muted pills and badges).
    #[inline]
    pub fn dim_on_surface2_color(&self) -> Color32 {
        let s2 = self.surface2_color();
        let dim = self.fg_dim_color();
        if wcag_contrast_ratio(dim, s2) >= 4.5 {
            dim
        } else {
            lerp_color(dim, self.fg_color(), 0.22)
        }
    }

    /// Display font (`ChakraPetch-Bold`) for technical panel/dial labels.
    #[inline]
    pub fn font_display(size: f32) -> FontId {
        FontId::new(size, FontFamily::Name(Arc::from("display")))
    }

    /// Bold tabular monospace (`JetBrainsMono-Bold`) for hero live telemetry values.
    #[inline]
    pub fn font_mono_bold(size: f32) -> FontId {
        FontId::new(size, FontFamily::Name(Arc::from("mono_bold")))
    }

    /// Regular tabular monospace (`JetBrainsMono-Regular`) for numeric readouts & console.
    #[inline]
    pub fn font_mono(size: f32) -> FontId {
        FontId::new(size, FontFamily::Monospace)
    }

    /// Body proportional font (`Inter-Regular`) for readable descriptions & tooltips.
    #[inline]
    pub fn font_body(size: f32) -> FontId {
        FontId::new(size, FontFamily::Proportional)
    }

    /// Installs embedded project typography (`ChakraPetch`, `Inter`, `JetBrainsMono`) once and
    /// applies flat border-driven visuals to the given `egui::Context`.
    pub fn apply_to_egui(&self, ctx: &egui::Context) {
        let font_key = egui::Id::unique("engine_sim_fonts_loaded_v1");
        let already_loaded = ctx.data(|d| d.get_temp::<bool>(font_key).unwrap_or(false));
        if !already_loaded {
            ctx.set_fonts(Self::build_font_definitions());
            ctx.data_mut(|d| d.insert_temp(font_key, true));
        }

        ctx.set_theme(egui::Theme::Dark);

        let r = self.rounding();
        let bg = self.bg_color();
        let surface = self.surface_color();
        let surface_2 = self.surface2_color();
        let surface_hover = self.surface_hover_color();
        let border = self.border_color();
        let border_soft = self.border_soft_color();
        let fg = self.fg_color();
        let fg_dim = self.fg_dim_color();
        let accent = self.accent_color();
        let orange = self.orange_color();
        let red = self.red_color();

        ctx.all_styles_mut(|style| {
            style.text_styles.insert(TextStyle::Small, Self::font_mono(9.5));
            style.text_styles.insert(TextStyle::Body, Self::font_body(12.5));
            style.text_styles.insert(TextStyle::Button, Self::font_display(11.0));
            style.text_styles.insert(TextStyle::Heading, Self::font_display(15.0));
            style.text_styles.insert(TextStyle::Monospace, Self::font_mono(11.5));

            style.spacing.item_spacing = egui::vec2(6.0, 4.0);
            style.spacing.button_padding = egui::vec2(7.0, 3.0);
            style.spacing.window_margin = egui::Margin::same(8);
            style.spacing.menu_margin = egui::Margin::same(6);
            style.spacing.slider_rail_height = 5.0;

            let v = &mut style.visuals;
            v.dark_mode = true;
            v.override_text_color = Some(fg);
            v.weak_text_color = Some(fg_dim);
            v.panel_fill = bg;
            v.window_fill = surface;
            v.extreme_bg_color = bg;
            v.faint_bg_color = surface_2;
            v.code_bg_color = surface_2;
            v.warn_fg_color = orange;
            v.error_fg_color = red;
            v.hyperlink_color = accent;
            v.window_corner_radius = r;
            v.menu_corner_radius = r;
            v.window_stroke = Stroke::new(1.0, border);
            v.window_shadow = Shadow::NONE;
            v.popup_shadow = Shadow::NONE;
            v.window_highlight_topmost = false;
            v.slider_trailing_fill = true;
            v.handle_shape = HandleShape::Rect { aspect_ratio: 0.65 };
            v.interact_cursor = Some(egui::CursorIcon::PointingHand);
            v.selection = Selection {
                bg_fill: accent.linear_multiply(0.28),
                stroke: Stroke::new(1.0, accent),
            };
            v.widgets = Widgets {
                noninteractive: WidgetVisuals {
                    weak_bg_fill: surface,
                    bg_fill: surface,
                    bg_stroke: Stroke::new(1.0, border_soft),
                    fg_stroke: Stroke::new(1.0, fg),
                    corner_radius: r,
                    expansion: 0.0,
                },
                inactive: WidgetVisuals {
                    weak_bg_fill: surface_2,
                    bg_fill: surface_2,
                    bg_stroke: Stroke::new(1.0, border_soft),
                    fg_stroke: Stroke::new(1.0, fg),
                    corner_radius: r,
                    expansion: 0.0,
                },
                hovered: WidgetVisuals {
                    weak_bg_fill: surface_hover,
                    bg_fill: surface_hover,
                    bg_stroke: Stroke::new(1.0, fg),
                    fg_stroke: Stroke::new(1.0, fg),
                    corner_radius: r,
                    expansion: 0.0,
                },
                active: WidgetVisuals {
                    weak_bg_fill: surface_hover,
                    bg_fill: surface_hover,
                    bg_stroke: Stroke::new(1.0, accent),
                    fg_stroke: Stroke::new(1.5, fg),
                    corner_radius: r,
                    expansion: 0.0,
                },
                open: WidgetVisuals {
                    weak_bg_fill: surface_2,
                    bg_fill: surface_2,
                    bg_stroke: Stroke::new(1.0, accent),
                    fg_stroke: Stroke::new(1.0, fg),
                    corner_radius: r,
                    expansion: 0.0,
                },
            };
        });
    }

    fn build_font_definitions() -> FontDefinitions {
        let mut fonts = FontDefinitions::default();

        fonts.font_data.insert(
            "chakra_petch_bold".to_owned(),
            Arc::new(FontData::from_static(include_bytes!(
                "../../../assets/fonts/ChakraPetch-Bold.ttf"
            ))),
        );
        fonts.font_data.insert(
            "inter_regular".to_owned(),
            Arc::new(FontData::from_static(include_bytes!(
                "../../../assets/fonts/Inter-Regular.ttf"
            ))),
        );
        fonts.font_data.insert(
            "jetbrains_mono_regular".to_owned(),
            Arc::new(FontData::from_static(include_bytes!(
                "../../../assets/fonts/JetBrainsMono-Regular.ttf"
            ))),
        );
        fonts.font_data.insert(
            "jetbrains_mono_bold".to_owned(),
            Arc::new(FontData::from_static(include_bytes!(
                "../../../assets/fonts/JetBrainsMono-Bold.ttf"
            ))),
        );

        if let Some(prop) = fonts.families.get_mut(&FontFamily::Proportional) {
            prop.insert(0, "chakra_petch_bold".to_owned());
            prop.insert(0, "inter_regular".to_owned());
        }
        if let Some(mono) = fonts.families.get_mut(&FontFamily::Monospace) {
            mono.insert(0, "jetbrains_mono_bold".to_owned());
            mono.insert(0, "jetbrains_mono_regular".to_owned());
        }

        fonts.families.insert(
            FontFamily::Name(Arc::from("display")),
            vec![
                "chakra_petch_bold".to_owned(),
                "inter_regular".to_owned(),
                "jetbrains_mono_bold".to_owned(),
            ],
        );
        fonts.families.insert(
            FontFamily::Name(Arc::from("mono_bold")),
            vec![
                "jetbrains_mono_bold".to_owned(),
                "jetbrains_mono_regular".to_owned(),
            ],
        );

        fonts
    }
}

/// Linearly blends two solid sRGB colors into an opaque flat color (`t` in `0.0..=1.0`).
#[inline]
pub fn lerp_color(a: Color32, b: Color32, t: f32) -> Color32 {
    let k = t.clamp(0.0, 1.0);
    let inv = 1.0 - k;
    Color32::from_rgb(
        (a.r() as f32 * inv + b.r() as f32 * k).round() as u8,
        (a.g() as f32 * inv + b.g() as f32 * k).round() as u8,
        (a.b() as f32 * inv + b.b() as f32 * k).round() as u8,
    )
}

/// Computes the WCAG 2.x relative-luminance contrast ratio between two opaque colors (`1.0..=21.0`).
pub fn wcag_contrast_ratio(c1: Color32, c2: Color32) -> f32 {
    fn rel_lum(c: Color32) -> f32 {
        fn lin(ch: u8) -> f32 {
            let v = ch as f32 / 255.0;
            if v <= 0.03928 {
                v / 12.92
            } else {
                ((v + 0.055) / 1.055).powf(2.4)
            }
        }
        0.2126 * lin(c.r()) + 0.7152 * lin(c.g()) + 0.0722 * lin(c.b())
    }
    let l1 = rel_lum(c1);
    let l2 = rel_lum(c2);
    let (hi, lo) = if l1 >= l2 { (l1, l2) } else { (l2, l1) };
    (hi + 0.05) / (lo + 0.05)
}

/// Parses `#RRGGBB` or `#RRGGBBAA` hex color strings cleanly without allocations.
pub fn parse_hex_color(hex: &str, fallback: Color32) -> Color32 {
    let raw = hex.trim().strip_prefix('#').unwrap_or(hex.trim());
    if !raw.is_ascii() {
        return fallback;
    }
    match raw.len() {
        6 => {
            if let (Ok(r), Ok(g), Ok(b)) = (
                u8::from_str_radix(&raw[0..2], 16),
                u8::from_str_radix(&raw[2..4], 16),
                u8::from_str_radix(&raw[4..6], 16),
            ) {
                Color32::from_rgb(r, g, b)
            } else {
                fallback
            }
        }
        8 => {
            if let (Ok(r), Ok(g), Ok(b), Ok(a)) = (
                u8::from_str_radix(&raw[0..2], 16),
                u8::from_str_radix(&raw[2..4], 16),
                u8::from_str_radix(&raw[4..6], 16),
                u8::from_str_radix(&raw[6..8], 16),
            ) {
                Color32::from_rgba_unmultiplied(r, g, b, a)
            } else {
                fallback
            }
        }
        _ => fallback,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_all_repo_themes() {
        let dir = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../../assets/themes"));
        let themes = UiTheme::load_all_from_dir(dir);
        assert!(themes.len() >= 5);
        assert_eq!(themes[0].name, "CLASSIC BLACK");
        assert!(!themes[0].use_metric);
        assert_eq!(themes[0].bg_color(), Color32::BLACK);
        assert_eq!(themes[0].border_color(), Color32::WHITE);
        let metric = themes
            .iter()
            .find(|t| t.name == "CLASSIC METRIC")
            .expect("classic_metric.json must be loaded");
        assert!(metric.use_metric);
        assert_eq!(metric.bg_color(), Color32::BLACK);
        assert_eq!(metric.border_color(), Color32::WHITE);
    }

    #[test]
    fn fallback_when_dir_missing() {
        let themes = UiTheme::load_all_from_dir(Path::new("/nonexistent/themes/path"));
        assert_eq!(themes.len(), 5);
        assert_eq!(themes[0].name, "CLASSIC BLACK");
        assert!(themes.iter().any(|t| t.name == "CLASSIC METRIC" && t.use_metric));
    }

    #[test]
    fn all_themes_meet_wcag_aa_telemetry_contrast() {
        let dir = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../../assets/themes"));
        let themes = UiTheme::load_all_from_dir(dir);
        for theme in &themes {
            let bg = theme.bg_color();
            let s2 = theme.surface2_color();
            assert!(
                wcag_contrast_ratio(theme.fg_color(), bg) >= 12.0,
                "{}: fg contrast on bg too low",
                theme.name
            );
            assert!(
                wcag_contrast_ratio(theme.fg_dim_color(), bg) >= 4.5,
                "{}: fg_dim contrast on bg below 4.5:1",
                theme.name
            );
            assert!(
                wcag_contrast_ratio(theme.dim_on_surface2_color(), s2) >= 4.5,
                "{}: dim_on_surface2 contrast below 4.5:1",
                theme.name
            );
            assert!(
                wcag_contrast_ratio(theme.accent_color(), bg) >= 7.0,
                "{}: accent contrast on bg below 7:1",
                theme.name
            );
            assert!(
                wcag_contrast_ratio(theme.red_color(), bg) >= 4.5,
                "{}: red contrast on bg below 4.5:1",
                theme.name
            );
            assert!(
                wcag_contrast_ratio(theme.bg_color(), theme.accent_color()) >= 4.5,
                "{}: active button contrast below 4.5:1",
                theme.name
            );
        }
    }
}
