//! Layer heights and slicing meshes into per-layer regions.
//!
//! Each layer is sliced at its mid-height. A vertex lying exactly on a
//! slicing plane is treated as above it (symbolic perturbation), so every
//! crossing lies strictly inside an edge and the loops stay closed without
//! special cases. A crossing is identified by the mesh edge it lies on,
//! which is shared by the two triangles of that edge, so chaining segments
//! into loops needs no distance tolerance on a watertight mesh.

use std::collections::HashMap;

use rayon::prelude::*;

use crate::expolygon::{difference, union_each};
use crate::{Coord, CoreError, ExPolygon, ModelObject, PartKind, Point2, Polygon, TriangleMesh};

/// Open chains whose ends lie closer than this, in mm, are joined. Chains
/// are open only when the mesh has holes or non-manifold edges.
const MAX_GAP_MM: f64 = 1.0;

/// One layer: the slab of the object between two heights.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Layer {
    /// Bottom of the layer, above the bed.
    pub bottom: Coord,
    /// Top of the layer, above the bed.
    pub top: Coord,
}

impl Layer {
    /// Layer thickness.
    #[must_use]
    pub fn height(&self) -> Coord {
        Coord::from_units(self.top.units() - self.bottom.units())
    }

    /// Height of the plane the layer's outline is taken from: its middle.
    #[must_use]
    pub fn slice_z(&self) -> Coord {
        Coord::from_units(self.bottom.units() + (self.top.units() - self.bottom.units()) / 2)
    }
}

/// Settings for [`adaptive_layers`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AdaptiveLayerSettings {
    /// Height of the first layer, which is never adapted.
    pub first_layer_height: Coord,
    /// Thinnest layer allowed.
    pub min_height: Coord,
    /// Thickest layer allowed.
    pub max_height: Coord,
    /// Largest allowed cusp, in mm: how far the stair-step of a layer may
    /// stand off a sloped surface. Smaller values give thinner layers on
    /// shallow slopes.
    pub max_cusp_mm: f64,
}

/// Equal layers from the bed to `object_height`.
///
/// The first layer has its own height; the last layer is shortened to end
/// at the top of the object, or merged into the layer below when it would
/// be less than half a layer.
///
/// # Arguments
///
/// * `object_height` - Top of the object above the bed.
/// * `first_layer_height` - Thickness of the first layer.
/// * `layer_height` - Thickness of every other layer.
///
/// # Returns
///
/// Layers from the bottom up, touching end to end. Empty when the object
/// height is not positive.
///
/// # Errors
///
/// Returns [`CoreError::InvalidLayerHeight`] if either height is not
/// positive.
///
/// # Examples
///
/// ```
/// use layerforge_core::{Coord, fixed_layers};
///
/// let mm = |value| Coord::from_mm(value).expect("in range");
/// let layers = fixed_layers(mm(1.0), mm(0.3), mm(0.2))?;
/// let tops: Vec<f64> = layers.iter().map(|layer| layer.top.to_mm()).collect();
/// assert_eq!(tops, [0.3, 0.5, 0.7, 0.9, 1.0]);
/// # Ok::<(), layerforge_core::CoreError>(())
/// ```
pub fn fixed_layers(
    object_height: Coord,
    first_layer_height: Coord,
    layer_height: Coord,
) -> Result<Vec<Layer>, CoreError> {
    check_height(first_layer_height)?;
    check_height(layer_height)?;
    let top = object_height.units();
    let mut layers = Vec::new();
    let mut bottom = 0;
    let mut height = first_layer_height.units();
    while bottom < top {
        push_layer(&mut layers, bottom, (bottom + height).min(top), height);
        bottom = layers.last().map_or(top, |layer: &Layer| layer.top.units());
        height = layer_height.units();
    }
    Ok(layers)
}

/// Layers whose thickness follows the surface slope (cusp-height method of
/// Dolenc and Makela, 1994): near-flat surfaces get thin layers, steep
/// walls get thick ones.
///
/// For a facet with unit normal `n`, a layer of height `h` leaves a stair
/// step that stands `h * |n.z|` off the surface. Each layer is made as
/// thick as possible while every facet it crosses keeps that cusp under
/// `max_cusp_mm`.
///
/// # Arguments
///
/// * `mesh` - The object, in plate coordinates.
/// * `settings` - Height limits and the allowed cusp.
///
/// # Returns
///
/// Layers from the bed to the top of the mesh. Empty for an empty mesh or
/// one entirely below the bed.
///
/// # Errors
///
/// Returns [`CoreError::InvalidLayerHeight`] if a height is not positive or
/// the minimum exceeds the maximum, and [`CoreError::InvalidCuspHeight`] if
/// the cusp is not a positive finite number.
pub fn adaptive_layers(
    mesh: &TriangleMesh,
    settings: &AdaptiveLayerSettings,
) -> Result<Vec<Layer>, CoreError> {
    check_height(settings.first_layer_height)?;
    check_height(settings.min_height)?;
    check_height(settings.max_height)?;
    if settings.min_height > settings.max_height {
        return Err(CoreError::InvalidLayerHeight {
            value_mm: settings.min_height.to_mm(),
        });
    }
    if !(settings.max_cusp_mm.is_finite() && settings.max_cusp_mm > 0.0) {
        return Err(CoreError::InvalidCuspHeight {
            value_mm: settings.max_cusp_mm,
        });
    }
    let Some(bounds) = mesh.bounding_box() else {
        return Ok(Vec::new());
    };
    let top = Coord::from_mm(f64::from(bounds.max.z))?.units();
    let steepness = SteepnessBins::new(mesh, settings);

    let (min, max) = (settings.min_height.units(), settings.max_height.units());
    let mut layers = Vec::new();
    let mut bottom = 0;
    let mut height = settings.first_layer_height.units();
    while bottom < top {
        push_layer(&mut layers, bottom, (bottom + height).min(top), height);
        bottom = layers.last().map_or(top, |layer: &Layer| layer.top.units());
        // Shrink until the steepest facet in the band allows the height.
        height = max;
        loop {
            let allowed = steepness.allowed_height(bottom, bottom + height, settings.max_cusp_mm);
            let next = allowed.clamp(min, max);
            if next >= height {
                break;
            }
            height = next;
        }
    }
    balance_last_layer(&mut layers, min, max);
    Ok(layers)
}

/// The top of the object can cut the last adaptive layer below the minimum
/// height. Merge it into the layer below when the two fit within the
/// maximum, else split the pair evenly: each half is then over half the
/// maximum, which is at least the minimum for any sensible limits.
fn balance_last_layer(layers: &mut Vec<Layer>, min: i64, max: i64) {
    let [.., below, last] = layers.as_mut_slice() else {
        return;
    };
    // The first layer keeps its fixed height.
    if last.height().units() >= min || below.bottom.units() == 0 {
        return;
    }
    if last.top.units() - below.bottom.units() <= max {
        below.top = last.top;
        layers.pop();
    } else {
        let middle = below.bottom.units() + (last.top.units() - below.bottom.units()) / 2;
        below.top = Coord::from_units(middle);
        last.bottom = Coord::from_units(middle);
    }
}

fn check_height(height: Coord) -> Result<(), CoreError> {
    if height.units() > 0 {
        Ok(())
    } else {
        Err(CoreError::InvalidLayerHeight {
            value_mm: height.to_mm(),
        })
    }
}

/// Append a layer, folding a sliver of under half the planned `height` into
/// the layer below.
fn push_layer(layers: &mut Vec<Layer>, bottom: i64, top: i64, height: i64) {
    match layers.last_mut() {
        Some(last) if top - bottom < height / 2 => last.top = Coord::from_units(top),
        _ => layers.push(Layer {
            bottom: Coord::from_units(bottom),
            top: Coord::from_units(top),
        }),
    }
}

/// The largest `|n.z|` of any facet in each thin band of height, so the
/// steepest facet in a layer is a short scan.
struct SteepnessBins {
    bin_units: i64,
    max_normal_z: Vec<f32>,
}

impl SteepnessBins {
    fn new(mesh: &TriangleMesh, settings: &AdaptiveLayerSettings) -> Self {
        // Bins of a quarter of the minimum layer resolve the thinnest layer.
        let bin_units = (settings.min_height.units() / 4).max(1);
        let top = mesh.bounding_box().map_or(0.0, |bounds| bounds.max.z);
        #[allow(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            clippy::cast_precision_loss
        )]
        let bin_count = (f64::from(top.max(0.0)) * 1e6 / bin_units as f64) as usize + 1;
        // Facets flatter than this never limit a layer below the maximum.
        #[allow(clippy::cast_possible_truncation)]
        let relevant = (settings.max_cusp_mm / settings.max_height.to_mm()) as f32;
        let vertices = mesh.vertices();
        let max_normal_z = mesh
            .triangles()
            .par_iter()
            // Each task folds into its own bin array, so give tasks enough
            // facets to outweigh allocating and merging that array.
            .with_min_len(1 << 16)
            .fold(
                || vec![0.0_f32; bin_count],
                |mut bins, triangle| {
                    let [a, b, c] = triangle.map(|index| vertices[index as usize]);
                    let normal = (b - a).cross(c - a).normalize_or_zero();
                    let steepness = normal.z.abs();
                    if steepness > relevant {
                        let low = a.z.min(b.z).min(c.z);
                        let high = a.z.max(b.z).max(c.z);
                        for bin in &mut bins[bin_range(low, high, bin_units, bin_count)] {
                            *bin = bin.max(steepness);
                        }
                    }
                    bins
                },
            )
            .reduce(
                || vec![0.0; bin_count],
                |mut left, right| {
                    for (l, r) in left.iter_mut().zip(right) {
                        *l = l.max(r);
                    }
                    left
                },
            );
        Self {
            bin_units,
            max_normal_z,
        }
    }

    /// The thickest layer the facets in `[bottom, top)` allow, in units.
    fn allowed_height(&self, bottom: i64, top: i64, max_cusp_mm: f64) -> i64 {
        let first = usize::try_from(bottom / self.bin_units).unwrap_or(0);
        let last = usize::try_from((top - 1) / self.bin_units).unwrap_or(0);
        let steepest = self
            .max_normal_z
            .get(first..=last.min(self.max_normal_z.len().saturating_sub(1)))
            .unwrap_or_default()
            .iter()
            .fold(0.0_f32, |acc, &value| acc.max(value));
        if steepest <= 0.0 {
            return i64::MAX;
        }
        #[allow(clippy::cast_possible_truncation)]
        let allowed = (max_cusp_mm / f64::from(steepest) * 1e6) as i64;
        allowed
    }
}

/// Bins touched by a facet spanning `low..=high` mm.
fn bin_range(low: f32, high: f32, bin_units: i64, bin_count: usize) -> std::ops::Range<usize> {
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        clippy::cast_precision_loss
    )]
    let to_bin = |z: f32| ((f64::from(z.max(0.0)) * 1e6) / bin_units as f64) as usize;
    let first = to_bin(low).min(bin_count);
    let last = (to_bin(high) + 1).min(bin_count);
    first..last
}

/// Slice a mesh into closed loops, one set per layer, in parallel.
///
/// Loops of the outside of a shell run counter-clockwise and loops of its
/// inside (holes) clockwise. Loops can overlap or intersect when the mesh
/// does; [`crate::union`] turns them into clean regions.
///
/// # Arguments
///
/// * `mesh` - Closed, consistently oriented mesh in plate coordinates.
/// * `layers` - Layers from the bottom up, as made by [`fixed_layers`] or
///   [`adaptive_layers`].
/// * `resolution` - Each loop is simplified so it moves by at most this
///   much (see [`Polygon::simplified`]); zero keeps every point.
///
/// # Returns
///
/// The loops of each layer, in layer order.
///
/// # Errors
///
/// Returns [`CoreError::CoordinateOutOfRange`] if the mesh lies outside the
/// supported coordinate range.
pub fn slice_mesh(
    mesh: &TriangleMesh,
    layers: &[Layer],
    resolution: Coord,
) -> Result<Vec<Vec<Polygon>>, CoreError> {
    let planes: Vec<f64> = layers.iter().map(|layer| layer.slice_z().to_mm()).collect();
    let buckets = LayerBuckets::new(mesh, &planes);
    planes
        .par_iter()
        .enumerate()
        .map(|(index, &plane)| {
            let loops = slice_plane(mesh, buckets.triangles(index), plane)?;
            if resolution.units() <= 0 {
                return Ok(loops);
            }
            Ok(loops
                .iter()
                .map(|polygon| polygon.simplified(resolution))
                .filter(|polygon| polygon.points().len() >= 3)
                .collect())
        })
        .collect()
}

/// Slice every part of an object and combine them into regions per layer:
/// the union of its normal parts minus the union of its negative volumes.
/// Modifiers and support blockers or enforcers do not change the outline.
///
/// # Arguments
///
/// * `object` - The object, in plate coordinates.
/// * `layers` - Layers from the bottom up.
/// * `resolution` - Largest distance outlines may move when simplified, as
///   for [`slice_mesh`].
///
/// # Returns
///
/// The regions of each layer, in layer order.
///
/// # Errors
///
/// Returns [`CoreError::CoordinateOutOfRange`] if a part lies outside the
/// supported coordinate range.
pub fn slice_object(
    object: &ModelObject,
    layers: &[Layer],
    resolution: Coord,
) -> Result<Vec<Vec<ExPolygon>>, CoreError> {
    let solid = slice_parts(object, layers, PartKind::Normal, resolution)?;
    let removed = slice_parts(object, layers, PartKind::NegativeVolume, resolution)?;
    if removed.iter().all(Vec::is_empty) {
        return Ok(solid);
    }
    Ok(solid
        .par_iter()
        .zip(&removed)
        .map(|(solid, removed)| difference(solid, removed))
        .collect())
}

/// Slice every part of one kind of an object, such as its support
/// blockers, and combine them per layer, in parallel.
///
/// # Arguments
///
/// * `object` - The object, in plate coordinates.
/// * `layers` - Layers from the bottom up.
/// * `kind` - Which parts to slice.
/// * `resolution` - Largest distance outlines may move when simplified, as
///   for [`slice_mesh`].
///
/// # Returns
///
/// The union of the parts' slices on each layer, in layer order; empty
/// layers when the object has no such parts.
///
/// # Errors
///
/// Returns [`CoreError::CoordinateOutOfRange`] if a part lies outside the
/// supported coordinate range.
pub fn slice_parts(
    object: &ModelObject,
    layers: &[Layer],
    kind: PartKind,
    resolution: Coord,
) -> Result<Vec<Vec<ExPolygon>>, CoreError> {
    let mut loops = vec![Vec::new(); layers.len()];
    for part in object.parts.iter().filter(|part| part.kind == kind) {
        let part_layers = slice_mesh(&part.mesh, layers, resolution)?;
        for (layer, part_loops) in loops.iter_mut().zip(part_layers) {
            layer.extend(part_loops);
        }
    }
    Ok(union_each(&loops))
}

/// For each layer, the triangles that cross its plane, stored back to back
/// (compressed sparse rows) so building it costs one pass over the
/// crossings.
struct LayerBuckets {
    starts: Vec<usize>,
    triangles: Vec<u32>,
}

impl LayerBuckets {
    fn new(mesh: &TriangleMesh, planes: &[f64]) -> Self {
        let vertices = mesh.vertices();
        // A triangle crosses plane `z` when its lowest vertex is below and
        // its highest at or above, so it crosses planes `first..last`.
        let spans: Vec<(usize, usize)> = mesh
            .triangles()
            .par_iter()
            .map(|triangle| {
                let heights = triangle.map(|index| f64::from(vertices[index as usize].z));
                let low = heights[0].min(heights[1]).min(heights[2]);
                let high = heights[0].max(heights[1]).max(heights[2]);
                let first = planes.partition_point(|&plane| plane <= low);
                let last = planes.partition_point(|&plane| plane <= high);
                (first, last)
            })
            .collect();
        let mut starts = vec![0; planes.len() + 1];
        for &(first, last) in &spans {
            for count in &mut starts[first + 1..=last] {
                *count += 1;
            }
        }
        for index in 1..starts.len() {
            starts[index] += starts[index - 1];
        }
        let mut next = starts.clone();
        let mut triangles = vec![0; starts[planes.len()]];
        for (triangle, &(first, last)) in (0_u32..).zip(&spans) {
            for slot in &mut next[first..last] {
                triangles[*slot] = triangle;
                *slot += 1;
            }
        }
        Self { starts, triangles }
    }

    fn triangles(&self, layer: usize) -> &[u32] {
        &self.triangles[self.starts[layer]..self.starts[layer + 1]]
    }
}

/// Key of the mesh edge between two vertices, the same from either side.
fn edge_key(a: u32, b: u32) -> u64 {
    (u64::from(a.min(b)) << 32) | u64::from(a.max(b))
}

/// Slice the given triangles at height `plane` (mm) into loops.
fn slice_plane(
    mesh: &TriangleMesh,
    candidates: &[u32],
    plane: f64,
) -> Result<Vec<Polygon>, CoreError> {
    let vertices = mesh.vertices();
    let triangles = mesh.triangles();
    let above = |index: u32| f64::from(vertices[index as usize].z) >= plane;
    // Where the plane crosses the edge between `a` and `b`. Interpolating
    // from the lower-numbered vertex makes both triangles of the edge
    // compute the identical point.
    let crossing = |a: u32, b: u32| -> Result<Point2, CoreError> {
        let (low, high) = (a.min(b) as usize, a.max(b) as usize);
        let (p, q) = (vertices[low].as_dvec3(), vertices[high].as_dvec3());
        let t = (plane - p.z) / (q.z - p.z);
        let point = p + (q - p) * t;
        Point2::from_mm(point.x, point.y)
    };

    // Each segment runs from the edge where the triangle's boundary goes
    // down through the plane to the edge where it comes back up. For a
    // counter-clockwise (outward-facing) triangle this keeps material on
    // the left, so outer loops run counter-clockwise.
    let mut segments = Vec::with_capacity(candidates.len());
    let mut points = HashMap::with_capacity(candidates.len());
    for &triangle in candidates {
        let corners = triangles[triangle as usize];
        let mut start = None;
        let mut end = None;
        for side in 0..3 {
            let (a, b) = (corners[side], corners[(side + 1) % 3]);
            match (above(a), above(b)) {
                (true, false) => start = Some(edge_key(a, b)),
                (false, true) => end = Some(edge_key(a, b)),
                _ => continue,
            }
            if let std::collections::hash_map::Entry::Vacant(slot) = points.entry(edge_key(a, b)) {
                slot.insert(crossing(a, b)?);
            }
        }
        if let (Some(start), Some(end)) = (start, end) {
            segments.push((start, end));
        }
    }
    let chains = chain_segments(&segments);
    Ok(close_chains(chains, &points))
}

/// A run of crossings, each the key of a mesh edge.
struct Chain {
    keys: Vec<u64>,
    closed: bool,
}

/// Follow segments end to start into chains.
fn chain_segments(segments: &[(u64, u64)]) -> Vec<Chain> {
    let by_start: HashMap<u64, usize> = segments
        .iter()
        .enumerate()
        .map(|(index, &(start, _))| (start, index))
        .collect();
    // A segment with no predecessor starts an open chain; walk those first
    // so open chains are not entered half way.
    let has_predecessor: std::collections::HashSet<u64> =
        segments.iter().map(|&(_, end)| end).collect();
    let mut used = vec![false; segments.len()];
    let mut chains = Vec::new();
    let open_starts =
        (0..segments.len()).filter(|&index| !has_predecessor.contains(&segments[index].0));
    let all = 0..segments.len();
    for first in open_starts.chain(all) {
        if used[first] {
            continue;
        }
        let mut keys = vec![segments[first].0];
        let mut current = first;
        let closed = loop {
            used[current] = true;
            let end = segments[current].1;
            if end == keys[0] {
                break true;
            }
            keys.push(end);
            match by_start.get(&end) {
                Some(&next) if !used[next] => current = next,
                _ => break false,
            }
        };
        chains.push(Chain { keys, closed });
    }
    chains
}

/// Turn chains into polygons: closed chains as they are, open chains joined
/// end to start across gaps up to [`MAX_GAP_MM`]; chains that cannot be
/// closed are dropped.
fn close_chains(chains: Vec<Chain>, points: &HashMap<u64, Point2>) -> Vec<Polygon> {
    let to_points = |keys: &[u64]| -> Vec<Point2> { keys.iter().map(|key| points[key]).collect() };
    let (closed, open): (Vec<Chain>, Vec<Chain>) =
        chains.into_iter().partition(|chain| chain.closed);
    let mut polygons: Vec<Polygon> = closed
        .iter()
        .filter_map(|chain| finish(to_points(&chain.keys)))
        .collect();

    let mut open: Vec<Vec<Point2>> = open.iter().map(|chain| to_points(&chain.keys)).collect();
    let max_gap = MAX_GAP_MM * 1e6;
    // Every chain holds at least its first crossing, so indexing its ends
    // cannot fail.
    while let Some(mut current) = open.pop() {
        let can_close = loop {
            let (head, tail) = (current[0], current[current.len() - 1]);
            let nearest = open
                .iter()
                .enumerate()
                .map(|(index, chain)| (distance(tail, chain[0]), index))
                .min_by(|a, b| a.0.total_cmp(&b.0));
            match nearest {
                Some((gap, index)) if gap <= max_gap && gap < distance(tail, head) => {
                    current.extend(open.swap_remove(index));
                }
                _ => break distance(tail, head) <= max_gap,
            }
        };
        if can_close {
            polygons.extend(finish(current));
        }
    }
    polygons
}

fn distance(a: Point2, b: Point2) -> f64 {
    #[allow(clippy::cast_precision_loss)]
    let (dx, dy) = (
        (a.x.units() - b.x.units()) as f64,
        (a.y.units() - b.y.units()) as f64,
    );
    dx.hypot(dy)
}

/// Drop repeated points; keep the loop if it still has an area.
fn finish(mut points: Vec<Point2>) -> Option<Polygon> {
    points.dedup();
    while points.len() > 1 && points.first() == points.last() {
        points.pop();
    }
    (points.len() >= 3).then(|| Polygon::new(points))
}

#[cfg(test)]
pub(crate) mod tests {
    use glam::Vec3;

    use super::*;
    use crate::{ObjectPart, union};

    fn mm(value: f64) -> Coord {
        Coord::from_mm(value).expect("in range")
    }

    /// Axis-aligned closed box from `min` to `max`, outward facing, or
    /// inward facing (a cavity) when `inside_out`.
    pub(crate) fn cuboid(min: Vec3, max: Vec3, inside_out: bool) -> TriangleMesh {
        let corner = |index: usize| {
            Vec3::new(
                if index & 1 == 0 { min.x } else { max.x },
                if index & 2 == 0 { min.y } else { max.y },
                if index & 4 == 0 { min.z } else { max.z },
            )
        };
        let vertices = (0..8).map(corner).collect();
        let mut triangles = vec![
            [0, 2, 1],
            [1, 2, 3], // bottom
            [4, 5, 6],
            [5, 7, 6], // top
            [0, 1, 4],
            [1, 5, 4], // front (y = min)
            [2, 6, 3],
            [3, 6, 7], // back
            [0, 4, 2],
            [2, 4, 6], // left
            [1, 3, 5],
            [3, 7, 5], // right
        ];
        if inside_out {
            for triangle in &mut triangles {
                triangle.swap(1, 2);
            }
        }
        TriangleMesh::new(vertices, triangles).expect("valid box")
    }

    fn total_area(regions: &[ExPolygon]) -> f64 {
        regions.iter().map(ExPolygon::area_mm2).sum()
    }

    #[test]
    fn fixed_layers_cover_the_object() {
        let layers = fixed_layers(mm(1.0), mm(0.3), mm(0.2)).expect("valid heights");

        assert_eq!(
            layers[0],
            Layer {
                bottom: mm(0.0),
                top: mm(0.3)
            }
        );
        for pair in layers.windows(2) {
            assert_eq!(pair[0].top, pair[1].bottom);
        }
        assert_eq!(layers.last().map(|layer| layer.top), Some(mm(1.0)));
        assert_eq!(layers[1].slice_z(), mm(0.4));
        assert_eq!(layers[1].height(), mm(0.2));
    }

    #[test]
    fn fixed_layers_fold_slivers_into_the_layer_below() {
        let layers = fixed_layers(mm(1.05), mm(0.2), mm(0.2)).expect("valid heights");

        assert_eq!(layers.len(), 5);
        assert_eq!(layers[4].bottom, mm(0.8));
        assert_eq!(layers[4].top, mm(1.05));
    }

    #[test]
    fn fixed_layers_reject_non_positive_heights() {
        assert!(matches!(
            fixed_layers(mm(1.0), mm(0.0), mm(0.2)),
            Err(CoreError::InvalidLayerHeight { .. })
        ));
        assert!(matches!(
            fixed_layers(mm(1.0), mm(0.2), mm(-0.1)),
            Err(CoreError::InvalidLayerHeight { .. })
        ));
        assert_eq!(fixed_layers(mm(0.0), mm(0.2), mm(0.2)), Ok(Vec::new()));
    }

    fn adaptive(max_cusp_mm: f64) -> AdaptiveLayerSettings {
        AdaptiveLayerSettings {
            first_layer_height: mm(0.2),
            min_height: mm(0.08),
            max_height: mm(0.32),
            max_cusp_mm,
        }
    }

    #[test]
    fn adaptive_layers_are_thick_on_vertical_walls() {
        let mesh = cuboid(Vec3::ZERO, Vec3::splat(10.0), false);

        let layers = adaptive_layers(&mesh, &adaptive(0.05)).expect("valid settings");

        // Walls allow the thickest layers; layers thin out only as they
        // approach the flat top, so its height is hit closely.
        assert_eq!(layers[0].height(), mm(0.2));
        let (body, near_top) = layers[1..].split_at(layers.len() - 5);
        assert!(body.iter().all(|layer| layer.height() == mm(0.32)));
        assert!(near_top.iter().any(|layer| layer.height() == mm(0.08)));
        assert_eq!(layers.last().map(|layer| layer.top), Some(mm(10.0)));
    }

    #[test]
    fn adaptive_layers_are_thin_on_shallow_slopes() {
        // A wedge rising 1 mm over 10 mm: the sloped face is almost flat.
        let vertices = vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(10.0, 0.0, 0.0),
            Vec3::new(10.0, 10.0, 0.0),
            Vec3::new(0.0, 10.0, 0.0),
            Vec3::new(10.0, 0.0, 1.0),
            Vec3::new(10.0, 10.0, 1.0),
        ];
        let triangles = vec![
            [0, 2, 1],
            [0, 3, 2],
            [1, 2, 5],
            [1, 5, 4],
            [0, 1, 4],
            [3, 5, 2],
            [0, 4, 5],
            [0, 5, 3],
        ];
        let wedge = TriangleMesh::new(vertices, triangles).expect("valid wedge");

        let layers = adaptive_layers(&wedge, &adaptive(0.05)).expect("valid settings");

        assert!(layers[1..].iter().all(|layer| layer.height() <= mm(0.08)));
    }

    #[test]
    fn adaptive_layers_never_end_below_the_minimum() {
        // 10.03 mm tall: plain clipping would leave a 0.03 mm top layer.
        let mesh = cuboid(Vec3::ZERO, Vec3::new(10.0, 10.0, 10.03), false);
        let settings = adaptive(0.05);

        let layers = adaptive_layers(&mesh, &settings).expect("valid settings");

        assert!(
            layers
                .iter()
                .all(|layer| layer.height() >= settings.min_height)
        );
        assert!(
            layers
                .iter()
                .all(|layer| layer.height() <= settings.max_height)
        );
        assert_eq!(layers.last().map(|layer| layer.top), Some(mm(10.03)));
    }

    #[test]
    fn adaptive_layers_validate_settings() {
        let mesh = cuboid(Vec3::ZERO, Vec3::ONE, false);
        let mut settings = adaptive(0.05);
        settings.min_height = mm(0.5);

        assert!(matches!(
            adaptive_layers(&mesh, &settings),
            Err(CoreError::InvalidLayerHeight { .. })
        ));
        assert!(matches!(
            adaptive_layers(&mesh, &adaptive(f64::NAN)),
            Err(CoreError::InvalidCuspHeight { .. })
        ));
        assert_eq!(
            adaptive_layers(&TriangleMesh::default(), &adaptive(0.05)),
            Ok(Vec::new())
        );
    }

    /// A closed prism with a regular `sides`-gon of radius 10 mm as its
    /// base, 2 mm tall.
    fn prism(sides: u32) -> TriangleMesh {
        #[allow(clippy::cast_precision_loss)]
        let ring = |z: f32| {
            (0..sides).map(move |index| {
                let angle = std::f32::consts::TAU * index as f32 / sides as f32;
                Vec3::new(20.0 + 10.0 * angle.cos(), 20.0 + 10.0 * angle.sin(), z)
            })
        };
        let mut vertices: Vec<Vec3> = ring(0.0).chain(ring(2.0)).collect();
        vertices.extend([Vec3::new(20.0, 20.0, 0.0), Vec3::new(20.0, 20.0, 2.0)]);
        let (bottom_centre, top_centre) = (2 * sides, 2 * sides + 1);
        let triangles = (0..sides)
            .flat_map(|index| {
                let next = (index + 1) % sides;
                [
                    [index, next, sides + next],
                    [index, sides + next, sides + index],
                    [bottom_centre, next, index],
                    [top_centre, sides + index, sides + next],
                ]
            })
            .collect();
        TriangleMesh::new(vertices, triangles).expect("valid prism")
    }

    #[test]
    fn resolution_simplifies_loops_without_losing_area() {
        let mesh = prism(2000);
        let layers = fixed_layers(mm(2.0), mm(0.2), mm(0.2)).expect("valid heights");

        let fine = slice_mesh(&mesh, &layers, Coord::default()).expect("in range");
        let simple = slice_mesh(&mesh, &layers, mm(0.012)).expect("in range");

        // Each side face's two triangles add two crossing points.
        assert_eq!(fine[0][0].points().len(), 4000);
        assert!(simple[0][0].points().len() < 200);
        // At most about 2/3 * 0.012 mm * the 63 mm perimeter is lost.
        let lost = fine[0][0].signed_area_mm2() - simple[0][0].signed_area_mm2();
        assert!((0.0..0.51).contains(&lost), "{lost}");
    }

    #[test]
    fn box_slices_into_one_counter_clockwise_square_per_layer() {
        let mesh = cuboid(Vec3::new(1.0, 2.0, 0.0), Vec3::new(11.0, 7.0, 3.0), false);
        let layers = fixed_layers(mm(3.0), mm(0.2), mm(0.2)).expect("valid heights");

        let slices = slice_mesh(&mesh, &layers, Coord::default()).expect("in range");

        assert_eq!(slices.len(), 15);
        for loops in &slices {
            assert_eq!(loops.len(), 1);
            assert!((loops[0].signed_area_mm2() - 50.0).abs() < 1e-9);
        }
    }

    #[test]
    fn plane_through_vertices_still_gives_closed_loops() {
        // Layers sliced at z = 1.0 and 2.0, exactly on the box's vertices.
        let mesh = cuboid(Vec3::ZERO, Vec3::new(4.0, 4.0, 2.0), false);
        let layers = [
            Layer {
                bottom: mm(0.5),
                top: mm(1.5),
            },
            Layer {
                bottom: mm(1.5),
                top: mm(2.5),
            },
        ];

        let slices = slice_mesh(&mesh, &layers, Coord::default()).expect("in range");

        assert!((slices[0][0].signed_area_mm2() - 16.0).abs() < 1e-9);
        assert!((slices[1][0].signed_area_mm2() - 16.0).abs() < 1e-9);
    }

    #[test]
    fn cavity_slices_into_a_clockwise_hole() {
        let mut mesh = cuboid(Vec3::ZERO, Vec3::splat(10.0), false);
        mesh.append(&cuboid(Vec3::splat(3.0), Vec3::splat(7.0), true))
            .expect("small meshes fit");
        let layer = [Layer {
            bottom: mm(4.9),
            top: mm(5.1),
        }];

        let slices = slice_mesh(&mesh, &layer, Coord::default()).expect("in range");
        let regions = union(&slices[0]);

        assert_eq!(regions.len(), 1);
        assert_eq!(regions[0].holes.len(), 1);
        assert!((regions[0].area_mm2() - 84.0).abs() < 1e-9);
    }

    /// A 10 x 0.5 x 1 mm box with the two triangles of one wall removed.
    fn box_without_wall(first_triangle: usize) -> TriangleMesh {
        let mesh = cuboid(Vec3::ZERO, Vec3::new(10.0, 0.5, 1.0), false);
        let mut triangles = mesh.triangles().to_vec();
        triangles.drain(first_triangle..first_triangle + 2);
        TriangleMesh::new(mesh.vertices().to_vec(), triangles).expect("valid")
    }

    #[test]
    fn small_gaps_in_open_meshes_are_closed() {
        // Without the 0.5 mm right wall, each slice is a U whose ends are
        // 0.5 mm apart: close enough to join.
        let layer = [Layer {
            bottom: mm(0.4),
            top: mm(0.6),
        }];

        let slices = slice_mesh(&box_without_wall(10), &layer, Coord::default()).expect("in range");

        assert_eq!(slices[0].len(), 1);
        assert!((slices[0][0].signed_area_mm2() - 5.0).abs() < 1e-9);
    }

    #[test]
    fn wide_gaps_in_open_meshes_are_dropped() {
        // Without the 10 mm front wall, the ends are 10 mm apart.
        let layer = [Layer {
            bottom: mm(0.4),
            top: mm(0.6),
        }];

        let slices = slice_mesh(&box_without_wall(4), &layer, Coord::default()).expect("in range");

        assert_eq!(slices[0], Vec::<Polygon>::new());
    }

    #[test]
    fn object_subtracts_negative_volumes_and_ignores_modifiers() {
        let mut object =
            ModelObject::from_mesh("block", cuboid(Vec3::ZERO, Vec3::splat(10.0), false));
        for (kind, min, max) in [
            (
                PartKind::NegativeVolume,
                Vec3::new(2.0, 2.0, -1.0),
                Vec3::new(4.0, 4.0, 11.0),
            ),
            (
                PartKind::Modifier,
                Vec3::new(6.0, 6.0, -1.0),
                Vec3::new(8.0, 8.0, 11.0),
            ),
            (
                PartKind::Normal,
                Vec3::new(9.0, 0.0, 0.0),
                Vec3::new(12.0, 10.0, 5.0),
            ),
        ] {
            object.parts.push(ObjectPart {
                kind,
                mesh: cuboid(min, max, false),
                ..ObjectPart::default()
            });
        }
        let layers = fixed_layers(mm(10.0), mm(0.2), mm(0.2)).expect("valid heights");

        let regions = slice_object(&object, &layers, Coord::default()).expect("in range");

        // Low layers: 10x10 block plus the 2 mm overhang of the second part,
        // minus the 2x2 hole; high layers: block minus hole.
        assert!((total_area(&regions[0]) - (100.0 + 20.0 - 4.0)).abs() < 1e-9);
        assert!((total_area(&regions[40]) - (100.0 - 4.0)).abs() < 1e-9);
        assert_eq!(regions[40][0].holes.len(), 1);
    }
}
