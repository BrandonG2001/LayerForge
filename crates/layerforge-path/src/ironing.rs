//! Ironing: a last pass over a finished surface, with lines much closer
//! than a normal fill and very little flow, so the hot nozzle smooths the
//! surface and the trickle of plastic fills its small gaps.

use std::str::FromStr;

use layerforge_core::{Coord, ExPolygon};

use crate::PathError;
use crate::infill::{
    ExtrusionPath, InfillPattern, InfillRole, InfillSettings, LayerPlace, fill_at_pitch,
};

/// Which surfaces are ironed.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum IroningType {
    /// None.
    #[default]
    Off,
    /// Every top surface.
    Top,
    /// Only the top surfaces of the object's last layer.
    Topmost,
    /// Every solid surface: top, bottom, bridges and internal solid.
    Solid,
}

impl FromStr for IroningType {
    type Err = PathError;

    /// Parse an ironing type by the name a project file uses for it.
    ///
    /// # Errors
    ///
    /// Returns [`PathError::UnknownIroningType`] for any name but
    /// `no ironing` (or `none`), `top`, `topmost` and `solid`.
    ///
    /// # Examples
    ///
    /// ```
    /// use layerforge_path::IroningType;
    ///
    /// assert_eq!("no ironing".parse::<IroningType>()?, IroningType::Off);
    /// assert_eq!("topmost".parse::<IroningType>()?, IroningType::Topmost);
    /// # Ok::<(), layerforge_path::PathError>(())
    /// ```
    fn from_str(name: &str) -> Result<Self, Self::Err> {
        match name.trim() {
            "no ironing" | "none" => Ok(Self::Off),
            "top" => Ok(Self::Top),
            "topmost" => Ok(Self::Topmost),
            "solid" => Ok(Self::Solid),
            other => Err(PathError::UnknownIroningType {
                name: other.to_owned(),
            }),
        }
    }
}

/// How to iron.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct IroningSettings {
    /// Which surfaces are ironed.
    pub kind: IroningType,
    /// How the ironing lines are laid.
    pub pattern: InfillPattern,
    /// Fraction of the surface's normal flow laid while ironing.
    pub flow_ratio: f64,
    /// Distance between ironing lines.
    pub spacing: Coord,
    /// Direction of the lines in degrees, or `None` to follow the ironed
    /// surface's own lines.
    pub angle_deg: Option<f64>,
}

impl IroningSettings {
    /// Whether a surface is ironed.
    ///
    /// # Arguments
    ///
    /// * `role` - The surface.
    /// * `last_layer` - Whether it is on the object's last layer.
    ///
    /// # Returns
    ///
    /// `true` if the settings iron it.
    #[must_use]
    pub fn irons(&self, role: InfillRole, last_layer: bool) -> bool {
        match self.kind {
            IroningType::Off => false,
            IroningType::Top => role == InfillRole::Top,
            IroningType::Topmost => role == InfillRole::Top && last_layer,
            IroningType::Solid => !matches!(role, InfillRole::Sparse | InfillRole::Ironing),
        }
    }
}

/// Ironing lines over an area that was filled with `surface`.
pub(crate) fn iron(
    area: &[ExPolygon],
    ironing: &IroningSettings,
    surface: &InfillSettings,
    layer: LayerPlace,
) -> Vec<ExtrusionPath> {
    let lines = InfillSettings {
        pattern: ironing.pattern,
        density: 1.0,
        angle_deg: ironing.angle_deg.unwrap_or(surface.angle_deg),
        alternate: ironing.angle_deg.is_none() && surface.alternate,
        flow: surface.flow,
        wall_overlap: 0.0,
    };
    let mut paths = fill_at_pitch(
        area,
        &lines,
        layer,
        InfillRole::Ironing,
        ironing.spacing.units().max(1),
    );
    for path in &mut paths {
        path.flow_ratio = ironing.flow_ratio;
    }
    paths
}

#[cfg(test)]
mod tests {
    use layerforge_core::{LayerSurfaces, Point2, Polygon, union};

    use super::*;
    use crate::{BridgeFill, Flow, SurfaceFill, fill_surfaces};

    fn mm(value: f64) -> Coord {
        Coord::from_mm(value).expect("in range")
    }

    fn square() -> Vec<ExPolygon> {
        let corner = |x, y| Point2::from_mm(x, y).expect("in range");
        union(&[Polygon::new(vec![
            corner(0.0, 0.0),
            corner(10.0, 0.0),
            corner(10.0, 10.0),
            corner(0.0, 10.0),
        ])])
    }

    fn solid() -> InfillSettings {
        InfillSettings {
            pattern: InfillPattern::Monotonic,
            density: 1.0,
            angle_deg: 45.0,
            alternate: true,
            flow: Flow::new(mm(0.42), mm(0.2)).expect("valid"),
            wall_overlap: 0.0,
        }
    }

    fn ironing(kind: IroningType) -> IroningSettings {
        IroningSettings {
            kind,
            pattern: InfillPattern::Rectilinear,
            flow_ratio: 0.15,
            spacing: mm(0.1),
            angle_deg: Some(0.0),
        }
    }

    fn place(last: bool) -> LayerPlace {
        LayerPlace {
            index: 3,
            z: mm(0.8),
            last,
        }
    }

    #[test]
    fn ironing_lines_are_close_and_carry_little_flow() {
        let lines = iron(
            &square(),
            &ironing(IroningType::Top),
            &solid(),
            place(false),
        );

        // 10 mm at most 0.1 mm apart, edge to edge: 101 lines.
        assert_eq!(lines.len(), 101);
        assert!(lines.iter().all(|line| line.role == InfillRole::Ironing));
        assert!(
            lines
                .iter()
                .all(|line| (line.flow_ratio - 0.15).abs() < 1e-12)
        );
        assert!(
            lines
                .iter()
                .all(|line| line.points[0].y == line.points[1].y)
        );
    }

    #[test]
    fn without_an_angle_ironing_follows_the_surface() {
        let mut follow = ironing(IroningType::Top);
        follow.angle_deg = None;

        let lines = iron(&square(), &follow, &solid(), place(false));

        // Layer 3 of a surface at 45 degrees that alternates: 135 degrees.
        let line = lines
            .iter()
            .find(|line| line.length_mm() > 5.0)
            .expect("long lines");
        let (dx, dy) = (
            line.points[1].x.to_mm() - line.points[0].x.to_mm(),
            line.points[1].y.to_mm() - line.points[0].y.to_mm(),
        );
        assert!((dx + dy).abs() < 1e-5);
    }

    #[test]
    fn types_choose_the_surfaces() {
        let cases = [
            (IroningType::Off, InfillRole::Top, true, false),
            (IroningType::Top, InfillRole::Top, false, true),
            (IroningType::Top, InfillRole::InternalSolid, false, false),
            (IroningType::Topmost, InfillRole::Top, false, false),
            (IroningType::Topmost, InfillRole::Top, true, true),
            (IroningType::Solid, InfillRole::Bottom, false, true),
            (IroningType::Solid, InfillRole::Sparse, false, false),
        ];

        for (kind, role, last, expected) in cases {
            assert_eq!(
                ironing(kind).irons(role, last),
                expected,
                "{kind:?} {role:?}"
            );
        }
    }

    #[test]
    fn surfaces_are_ironed_last() {
        let surfaces = LayerSurfaces {
            top: square(),
            ..LayerSurfaces::default()
        };
        let fill = SurfaceFill {
            sparse: solid(),
            internal_solid: solid(),
            bridge: BridgeFill::like(solid()),
            bottom: solid(),
            top: solid(),
            ironing: ironing(IroningType::Topmost),
        };

        let middle = fill_surfaces(
            &square(),
            std::slice::from_ref(&surfaces),
            &[fill],
            place(false),
        );
        let last = fill_surfaces(&square(), &[surfaces], &[fill], place(true));

        assert!(middle.iter().all(|line| line.role == InfillRole::Top));
        let first_ironing = last
            .iter()
            .position(|line| line.role == InfillRole::Ironing)
            .expect("the last layer is ironed");
        assert_eq!(first_ironing, middle.len());
        assert!(
            last[first_ironing..]
                .iter()
                .all(|line| line.role == InfillRole::Ironing)
        );
    }

    #[test]
    fn types_parse_by_name() {
        assert_eq!("solid".parse(), Ok(IroningType::Solid));
        assert_eq!("none".parse(), Ok(IroningType::Off));
        assert_eq!(
            "everything".parse::<IroningType>(),
            Err(PathError::UnknownIroningType {
                name: "everything".to_owned()
            })
        );
    }
}
