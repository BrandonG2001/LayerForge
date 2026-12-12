//! Colour themes: dark (the default), light, dark blue and gray.

use eframe::egui::{Color32, Visuals};

/// One of the interface's colour themes.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum Theme {
    /// egui's dark theme.
    #[default]
    Dark,
    /// egui's light theme.
    Light,
    /// Dark, with navy panels and blue accents.
    DarkBlue,
    /// Dark, in neutral mid grays.
    Gray,
}

impl Theme {
    /// Every theme, in menu order.
    pub const ALL: [Self; 4] = [Self::Dark, Self::Light, Self::DarkBlue, Self::Gray];

    /// The theme's name as the menu shows it.
    ///
    /// # Returns
    ///
    /// A short display name, such as `"Dark blue"`.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Dark => "Dark",
            Self::Light => "Light",
            Self::DarkBlue => "Dark blue",
            Self::Gray => "Gray",
        }
    }

    /// egui's colours and widget styles for this theme.
    ///
    /// # Returns
    ///
    /// The visuals to pass to `egui::Context::set_visuals`.
    #[must_use]
    pub fn visuals(self) -> Visuals {
        match self {
            Self::Dark => Visuals::dark(),
            Self::Light => Visuals::light(),
            Self::DarkBlue => tinted(
                Color32::from_rgb(16, 24, 40),
                Color32::from_rgb(24, 36, 58),
                Color32::from_rgb(60, 130, 220),
            ),
            Self::Gray => tinted(
                Color32::from_rgb(52, 52, 54),
                Color32::from_rgb(64, 64, 66),
                Color32::from_rgb(150, 150, 155),
            ),
        }
    }

    /// The colour behind the 3D view, slightly apart from the panels so the
    /// bed and the model stand out.
    ///
    /// # Returns
    ///
    /// An sRGB colour.
    #[must_use]
    pub fn viewport_background(self) -> Color32 {
        match self {
            Self::Dark => Color32::from_rgb(38, 40, 44),
            Self::Light => Color32::from_rgb(222, 226, 232),
            Self::DarkBlue => Color32::from_rgb(22, 32, 52),
            Self::Gray => Color32::from_rgb(76, 76, 80),
        }
    }
}

/// A dark theme with its own panel, window and accent colours.
fn tinted(panel: Color32, window: Color32, accent: Color32) -> Visuals {
    // `..Visuals::dark()` is struct update syntax: every field not named
    // here is copied from the dark theme, like `dataclasses.replace`.
    let mut visuals = Visuals {
        panel_fill: panel,
        window_fill: window,
        extreme_bg_color: panel.gamma_multiply(0.7),
        faint_bg_color: window,
        hyperlink_color: accent,
        ..Visuals::dark()
    };
    visuals.selection.bg_fill = accent.gamma_multiply(0.6);
    visuals.widgets.noninteractive.bg_fill = panel;
    visuals.widgets.inactive.bg_fill = window;
    visuals.widgets.inactive.weak_bg_fill = window;
    visuals.widgets.hovered.weak_bg_fill = accent.gamma_multiply(0.4);
    visuals.widgets.active.weak_bg_fill = accent.gamma_multiply(0.6);
    visuals
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_default_theme_is_dark() {
        assert_eq!(Theme::default(), Theme::Dark);
        assert!(Theme::default().visuals().dark_mode);
    }

    #[test]
    fn only_the_light_theme_is_light() {
        let light: Vec<Theme> = Theme::ALL
            .into_iter()
            .filter(|theme| !theme.visuals().dark_mode)
            .collect();

        assert_eq!(light, vec![Theme::Light]);
    }

    #[test]
    fn every_theme_has_its_own_panels_and_name() {
        for (index, theme) in Theme::ALL.iter().enumerate() {
            for other in &Theme::ALL[index + 1..] {
                assert_ne!(theme.visuals().panel_fill, other.visuals().panel_fill);
                assert_ne!(theme.label(), other.label());
                assert_ne!(theme.viewport_background(), other.viewport_background());
            }
        }
    }
}
