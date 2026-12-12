//! The prime tower from the project's settings: its size, what each
//! filament change purges into it, and where on the bed it stands.

use anyhow::{Result, bail};
use layerforge_core::{Coord, Point2, SettingValue, Settings};
use layerforge_gcode::{FlushVolumes, PlannedLayer, PrimeTower, Purges};

use super::{SlicedPlate, line_width, number};

/// What a change purges when the project's flush matrix does not cover
/// the filaments, in mm^3: Creality's default flush volume.
const DEFAULT_FLUSH_VOLUME: f64 = 140.0;
/// The tower's width in mm when the project does not set it.
const DEFAULT_TOWER_WIDTH: f64 = 35.0;
/// The brim round the tower in mm when the project does not set it.
const DEFAULT_TOWER_BRIM: f64 = 3.0;
/// Room kept between the tower's brim and the objects or the bed's edge,
/// in mm, for skirts, brims and the nozzle's approach.
const TOWER_CLEARANCE: f64 = 10.0;
/// The bed when the project does not give `printable_area`, in mm.
const DEFAULT_BED: [f64; 4] = [0.0, 0.0, 220.0, 220.0];

/// Add a prime tower to the planned layers when `enable_prime_tower` is
/// on and some layer changes filament: `prime_tower_width` wide with a
/// `prime_tower_brim_width` brim, purging the `flush_volumes_matrix`
/// (times `flush_multiplier`) after each change, less what the objects'
/// `flush_into_infill`, `flush_into_objects` and `flush_into_support`
/// lines take, at `wipe_tower_x` and `wipe_tower_y`, or when both are 0,
/// where [`tower_corner`] finds room. With nothing left to purge there is
/// no tower.
///
/// # Errors
///
/// Returns an error if a size is out of range, or the tower fits nowhere
/// on the bed beside the objects.
pub(super) fn add_prime_tower(
    settings: &Settings,
    plate: &SlicedPlate,
    layers: &mut [PlannedLayer],
) -> Result<()> {
    if number::<u8>(settings, "enable_prime_tower").is_none_or(|on| on == 0) {
        return Ok(());
    }
    let flush = flush_volumes(settings);
    let mut tower = PrimeTower {
        corner: Point2::default(),
        width: Coord::from_mm(
            number(settings, "prime_tower_width").unwrap_or(DEFAULT_TOWER_WIDTH),
        )?,
        line_width: line_width(settings, "line_width", false)?,
        brim_width: Coord::from_mm(
            number(settings, "prime_tower_brim_width").unwrap_or(DEFAULT_TOWER_BRIM),
        )?,
    };
    let mut purges = Purges::new(layers, &flush);
    purges.absorb(layers);
    let Some(depth) = tower.depth(layers, &purges) else {
        return Ok(());
    };
    tower.corner = tower_corner(settings, plate, &tower, depth)?;
    tower.add_to(layers, depth, &purges);
    Ok(())
}

/// What each change purges: `flush_volumes_matrix` by rows when it covers
/// two filaments or more, else [`DEFAULT_FLUSH_VOLUME`], times
/// `flush_multiplier`.
fn flush_volumes(settings: &Settings) -> FlushVolumes {
    let multiplier: f64 = number(settings, "flush_multiplier").unwrap_or(1.0);
    let values: Vec<f64> = match settings.get("flush_volumes_matrix") {
        Some(SettingValue::List(values)) => values
            .iter()
            .filter_map(|value| value.trim().parse::<f64>().ok())
            .map(|volume| volume * multiplier)
            .collect(),
        _ => Vec::new(),
    };
    FlushVolumes::matrix(values)
        .filter(|flush| matches!(flush, FlushVolumes::Matrix { count, .. } if *count > 1))
        .unwrap_or(FlushVolumes::Uniform(DEFAULT_FLUSH_VOLUME * multiplier))
}

/// The bed's lowest and highest X and Y in mm, from `printable_area`'s
/// corners (`0x0`, `220x0` and so on).
fn bed_bounds(settings: &Settings) -> [f64; 4] {
    let corners: Vec<(f64, f64)> = match settings.get("printable_area") {
        Some(SettingValue::List(corners)) => corners
            .iter()
            .filter_map(|corner| {
                let (x, y) = corner.split_once('x')?;
                Some((x.trim().parse().ok()?, y.trim().parse().ok()?))
            })
            .collect(),
        _ => Vec::new(),
    };
    if corners.len() < 3 {
        return DEFAULT_BED;
    }
    corners.iter().fold(
        [f64::MAX, f64::MAX, f64::MIN, f64::MIN],
        |[low_x, low_y, high_x, high_y], &(x, y)| {
            [low_x.min(x), low_y.min(y), high_x.max(x), high_y.max(y)]
        },
    )
}

/// The lowest and highest X and Y in mm of every object's outline on
/// every layer, or `None` for an empty plate.
fn objects_bounds(plate: &SlicedPlate) -> Option<[f64; 4]> {
    plate
        .objects
        .iter()
        .flat_map(|object| object.sliced.outline().iter().flatten())
        .flat_map(|area| area.contour.points())
        .map(|point| (point.x.to_mm(), point.y.to_mm()))
        .fold(None, |bounds, (x, y)| {
            let [low_x, low_y, high_x, high_y] =
                bounds.unwrap_or([f64::MAX, f64::MAX, f64::MIN, f64::MIN]);
            Some([low_x.min(x), low_y.min(y), high_x.max(x), high_y.max(y)])
        })
}

/// Where the tower's front left corner goes: at `wipe_tower_x` and
/// `wipe_tower_y` if either is set, else the first place that keeps
/// [`TOWER_CLEARANCE`] from the objects and the bed's edge, trying the
/// back of the bed in the middle, right of the objects, left of them,
/// then the front in the middle.
///
/// # Errors
///
/// Returns an error if the corner is out of range or nowhere fits.
fn tower_corner(
    settings: &Settings,
    plate: &SlicedPlate,
    tower: &PrimeTower,
    depth: Coord,
) -> Result<Point2> {
    let x: f64 = number(settings, "wipe_tower_x").unwrap_or(0.0);
    let y: f64 = number(settings, "wipe_tower_y").unwrap_or(0.0);
    if x != 0.0 || y != 0.0 {
        return Ok(Point2::from_mm(x, y)?);
    }
    let [bed_low_x, bed_low_y, bed_high_x, bed_high_y] = bed_bounds(settings);
    let (width, depth) = (tower.width.to_mm(), depth.to_mm());
    let margin = tower.brim_width.to_mm() + TOWER_CLEARANCE;
    let middle = f64::midpoint(bed_low_x, bed_high_x) - width / 2.0;
    let objects = objects_bounds(plate);
    let mut candidates = vec![(middle, bed_high_y - margin - depth)];
    if let Some([low_x, low_y, high_x, _]) = objects {
        let front = low_y.max(bed_low_y + margin);
        candidates.push((high_x + margin, front));
        candidates.push((low_x - margin - width, front));
    }
    candidates.push((middle, bed_low_y + margin));
    let fits = |&(x, y): &(f64, f64)| {
        let on_bed = x >= bed_low_x + margin
            && y >= bed_low_y + margin
            && x + width <= bed_high_x - margin
            && y + depth <= bed_high_y - margin;
        let clear = objects.is_none_or(|[low_x, low_y, high_x, high_y]| {
            x + width + margin <= low_x
                || x >= high_x + margin
                || y + depth + margin <= low_y
                || y >= high_y + margin
        });
        on_bed && clear
    };
    let Some((x, y)) = candidates.into_iter().find(fits) else {
        bail!(
            "the {width:.0} x {depth:.0} mm prime tower does not fit on the bed beside the \
             objects; set wipe_tower_x and wipe_tower_y or move the objects"
        );
    };
    Ok(Point2::from_mm(x, y)?)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn settings(pairs: &[(&str, SettingValue)]) -> Settings {
        let mut settings = Settings::default();
        for (key, value) in pairs {
            settings.insert(*key, value.clone());
        }
        settings
    }

    fn list(values: &[&str]) -> SettingValue {
        SettingValue::List(values.iter().map(|&value| value.to_owned()).collect())
    }

    #[test]
    fn flush_volumes_come_from_the_matrix_times_the_multiplier() {
        let flush = flush_volumes(&settings(&[
            ("flush_volumes_matrix", list(&["0", "100", "200", "0"])),
            ("flush_multiplier", SettingValue::Single("1.5".into())),
        ]));

        assert!((flush.volume(0, 1) - 150.0).abs() < 1e-9);
        assert!((flush.volume(1, 0) - 300.0).abs() < 1e-9);
        // One filament's matrix covers no change.
        let single = flush_volumes(&settings(&[("flush_volumes_matrix", list(&["0"]))]));
        assert_eq!(single, FlushVolumes::Uniform(DEFAULT_FLUSH_VOLUME));
    }

    #[test]
    fn the_bed_comes_from_its_corners() {
        let bed = bed_bounds(&settings(&[(
            "printable_area",
            list(&["0x0", "300x0", "300x250", "0x250"]),
        )]));

        assert_eq!(bed, [0.0, 0.0, 300.0, 250.0]);
        assert_eq!(bed_bounds(&Settings::default()), DEFAULT_BED);
    }
}
