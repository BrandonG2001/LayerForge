//! Repeatable noise: hashed random numbers, and coherent noise that
//! changes smoothly through space for fuzzy skin.

/// A number in [0, 1) that depends only on `seed`, from the `SplitMix64`
/// generator (Steele, Lea and Flood, 2014).
pub(crate) fn random_fraction(seed: u64) -> f64 {
    // The top 53 bits fill an f64's mantissa exactly.
    #[allow(clippy::cast_precision_loss)]
    let fraction = (split_mix(seed) >> 11) as f64 / (1_u64 << 53) as f64;
    fraction
}

/// Combine two numbers into one seed.
pub(crate) fn seed(first: u64, second: u64) -> u64 {
    split_mix(first).wrapping_add(second)
}

/// The `SplitMix64` output for state `seed`: every bit of the result
/// depends on every bit of the seed.
fn split_mix(seed: u64) -> u64 {
    let mut mixed = seed.wrapping_add(0x9E37_79B9_7F4A_7C15);
    mixed = (mixed ^ (mixed >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    mixed = (mixed ^ (mixed >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    mixed ^ (mixed >> 31)
}

/// Gradient noise after Perlin, "Improving noise" (SIGGRAPH 2002): smooth,
/// about -1 to 1, varying over about a unit.
#[derive(Debug, Clone)]
pub(crate) struct Perlin {
    /// A shuffle of 0 to 255, written out twice so lookups need no wrap.
    permutation: [u8; 512],
}

impl Perlin {
    /// Noise whose shuffle is fixed by `seed`.
    pub(crate) fn new(seed: u64) -> Self {
        let mut shuffle: [u8; 256] = std::array::from_fn(|index| {
            #[allow(clippy::cast_possible_truncation)] // 0 to 255 fit.
            let value = index as u8;
            value
        });
        // Fisher-Yates, each swap drawn from the hash.
        for index in (1..256).rev() {
            #[allow(clippy::cast_possible_truncation)] // Below 256.
            let other = (split_mix(seed.wrapping_add(index as u64)) % (index as u64 + 1)) as usize;
            shuffle.swap(index, other);
        }
        Self {
            permutation: std::array::from_fn(|index| shuffle[index % 256]),
        }
    }

    /// The noise at a point.
    pub(crate) fn at(&self, x: f64, y: f64, z: f64) -> f64 {
        // The unit cell holding the point, wrapped to the table, and where
        // in it the point lies.
        let cell = |value: f64| {
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            let index = (value.floor() as i64).rem_euclid(256) as usize;
            (index, value - value.floor())
        };
        let [(cell_x, at_x), (cell_y, at_y), (cell_z, at_z)] = [x, y, z].map(cell);
        let [ease_x, ease_y, ease_z] = [at_x, at_y, at_z].map(fade);
        let hash = |index: usize| usize::from(self.permutation[index]);
        // Each corner's hash, as `[x][y]` for the low z corner; the high z
        // corner's is one more.
        let low_x = hash(cell_x) + cell_y;
        let high_x = hash(cell_x + 1) + cell_y;
        let corners = [
            [hash(low_x) + cell_z, hash(low_x + 1) + cell_z],
            [hash(high_x) + cell_z, hash(high_x + 1) + cell_z],
        ];
        // The gradient at corner (dx, dy, dz) dotted with the offset from it.
        let corner = |dx: usize, dy: usize, dz: usize| {
            #[allow(clippy::cast_precision_loss)] // 0 or 1.
            let offset = |at: f64, step: usize| at - step as f64;
            gradient(
                hash(corners[dx][dy] + dz),
                [offset(at_x, dx), offset(at_y, dy), offset(at_z, dz)],
            )
        };
        let along_x = |dy, dz| lerp(ease_x, corner(0, dy, dz), corner(1, dy, dz));
        let along_y = |dz| lerp(ease_y, along_x(0, dz), along_x(1, dz));
        lerp(ease_z, along_y(0), along_y(1))
    }
}

/// Perlin's easing curve, 6t^5 - 15t^4 + 10t^3, flat at both ends.
fn fade(t: f64) -> f64 {
    t * t * t * (t * (t * 6.0 - 15.0) + 10.0)
}

fn lerp(t: f64, from: f64, to: f64) -> f64 {
    from + t * (to - from)
}

/// The dot product of an offset with one of the twelve cube-edge
/// directions, chosen by the low bits of `hash`.
fn gradient(hash: usize, [x, y, z]: [f64; 3]) -> f64 {
    let low = hash & 15;
    let first = if low < 8 { x } else { y };
    let second = match low {
        0..=3 => y,
        12 | 14 => x,
        _ => z,
    };
    let first = if low & 1 == 0 { first } else { -first };
    let second = if low & 2 == 0 { second } else { -second };
    first + second
}

/// The distance from a point to the nearest of one random point per unit
/// cell (Worley, "A cellular texture basis function", SIGGRAPH 1996),
/// rescaled to about -1 to 1.
pub(crate) fn cellular(seed: u64, x: f64, y: f64, z: f64) -> f64 {
    #[allow(clippy::cast_possible_truncation)]
    let base = [x, y, z].map(|value| value.floor() as i64);
    let mut nearest = f64::INFINITY;
    for dx in -1..=1 {
        for dy in -1..=1 {
            for dz in -1..=1 {
                let cell = [base[0] + dx, base[1] + dy, base[2] + dz];
                // The bits of negative cell numbers, kept as they are.
                let key = cell.iter().fold(seed, |key, &part| {
                    self::seed(key, u64::from_ne_bytes(part.to_ne_bytes()))
                });
                #[allow(clippy::cast_precision_loss)]
                let feature = [0, 1, 2]
                    .map(|axis| cell[axis] as f64 + random_fraction(self::seed(key, axis as u64)));
                let distance =
                    (feature[0] - x).powi(2) + (feature[1] - y).powi(2) + (feature[2] - z).powi(2);
                nearest = nearest.min(distance);
            }
        }
    }
    // A point lies at most about 0.9 from the nearest feature point.
    (nearest.sqrt() / 0.9).min(1.0) * 2.0 - 1.0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn random_fractions_are_repeatable_and_spread() {
        let values: Vec<f64> = (0..1000).map(random_fraction).collect();

        assert_eq!(values, (0..1000).map(random_fraction).collect::<Vec<_>>());
        assert!(values.iter().all(|value| (0.0..1.0).contains(value)));
        let mean = values.iter().sum::<f64>() / 1000.0;
        assert!((mean - 0.5).abs() < 0.05, "{mean}");
    }

    #[test]
    fn perlin_noise_is_smooth_and_zero_on_the_lattice() {
        let noise = Perlin::new(7);

        assert!(noise.at(3.0, -2.0, 5.0).abs() < 1e-12);
        let mut previous = noise.at(0.0, 0.3, 0.7);
        for step in 1..1000 {
            let x = f64::from(step) * 0.001;
            let value = noise.at(x, 0.3, 0.7);
            assert!(value.abs() <= 1.5, "{value}");
            assert!((value - previous).abs() < 0.01, "{x}");
            previous = value;
        }
    }

    #[test]
    fn cellular_noise_is_low_at_feature_points() {
        let values: Vec<f64> = (0..200)
            .map(|step| cellular(1, f64::from(step) * 0.05, 0.5, 0.5))
            .collect();

        assert!(values.iter().all(|value| (-1.0..=1.0).contains(value)));
        let (low, high) = values
            .iter()
            .fold((f64::MAX, f64::MIN), |(low, high), &value| {
                (low.min(value), high.max(value))
            });
        assert!(high - low > 0.5, "{low} {high}");
    }
}
