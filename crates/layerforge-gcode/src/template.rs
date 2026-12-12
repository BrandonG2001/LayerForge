//! Custom G-code with placeholders, as printer profiles write it: a name
//! in square brackets (`[nozzle_temperature]`) or braces
//! (`{nozzle_temperature}`), the braces form also taking an index into a
//! list setting (`{nozzle_temperature[0]}`).
//!
//! Placeholders whose names are not known are left as they are, so a
//! template can be filled in steps: settings first, then each layer's
//! height and number as it is written.

/// The custom G-code written around the print.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct GcodeTemplates {
    /// Written before the first layer.
    pub start: String,
    /// Written after the last layer.
    pub end: String,
    /// Written at the start of every layer, before it moves up.
    pub before_layer_change: String,
    /// Written at the start of every layer, after the layer comments.
    pub layer_change: String,
    /// Written to load another filament, after retracting; its
    /// `[previous_extruder]`, `[next_extruder]`, `[layer_num]`,
    /// `[layer_z]` and `[toolchange_z]` are filled in as it is written.
    /// Empty writes `T` and the filament's number.
    pub change_filament: String,
}

/// Fill in the placeholders of a template.
///
/// # Arguments
///
/// * `template` - The custom G-code.
/// * `lookup` - The value of a placeholder, given its name and index (if
///   it has one); `None` leaves the placeholder as it is.
///
/// # Returns
///
/// The G-code with every known placeholder replaced.
///
/// # Examples
///
/// ```
/// use layerforge_gcode::fill_template;
///
/// let filled = fill_template("M104 S[temp] ; {other} {list[1]}", |name, index| {
///     match (name, index) {
///         ("temp", None) => Some("215".to_owned()),
///         ("list", Some(1)) => Some("b".to_owned()),
///         _ => None,
///     }
/// });
///
/// assert_eq!(filled, "M104 S215 ; {other} b");
/// ```
pub fn fill_template(
    template: &str,
    lookup: impl Fn(&str, Option<usize>) -> Option<String>,
) -> String {
    let mut filled = String::with_capacity(template.len());
    let mut rest = template;
    while let Some(open) = rest.find(['[', '{']) {
        filled.push_str(&rest[..open]);
        let close = if rest[open..].starts_with('[') {
            ']'
        } else {
            '}'
        };
        // A well-formed placeholder: its name, index and where it ends.
        let found = rest[open + 1..].find(close).and_then(|length| {
            let (name, index) = placeholder(&rest[open + 1..open + 1 + length], close == '}')?;
            Some((name, index, open + length + 2))
        });
        if let Some((name, index, after)) = found {
            // Unknown names stay as written, brackets and all.
            match lookup(name, index) {
                Some(value) => filled.push_str(&value),
                None => filled.push_str(&rest[open..after]),
            }
            rest = &rest[after..];
        } else {
            filled.push_str(&rest[open..=open]);
            rest = &rest[open + 1..];
        }
    }
    filled.push_str(rest);
    filled
}

/// The names of the placeholders in a template, in order, repeats
/// included.
///
/// # Arguments
///
/// * `template` - The custom G-code.
///
/// # Returns
///
/// Each placeholder's name.
#[must_use]
pub fn placeholders(template: &str) -> Vec<String> {
    let names = std::cell::RefCell::new(Vec::new());
    fill_template(template, |name, _| {
        names.borrow_mut().push(name.to_owned());
        None
    });
    names.into_inner()
}

/// A placeholder's name and index, if `inside` is one: a name of
/// letters, digits and underscores, with `[index]` after it in braces.
fn placeholder(inside: &str, braces: bool) -> Option<(&str, Option<usize>)> {
    let (name, index) = match inside.split_once('[') {
        Some((name, index)) if braces => {
            (name, Some(index.strip_suffix(']')?.trim().parse().ok()?))
        }
        Some(_) => return None,
        None => (inside, None),
    };
    let valid = !name.is_empty()
        && name
            .chars()
            .all(|letter| letter.is_ascii_alphanumeric() || letter == '_');
    valid.then_some((name, index))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unknown_and_malformed_placeholders_stay() {
        let template = "G1 [a] [b c] {d[x]} [ {e} [unclosed";

        let filled = fill_template(template, |name, _| (name == "a").then(|| "1".to_owned()));

        assert_eq!(filled, "G1 1 [b c] {d[x]} [ {e} [unclosed");
    }

    #[test]
    fn placeholders_are_listed_in_order() {
        assert_eq!(
            placeholders("M140 S[bed] M104 S{nozzle[0]} [bed]"),
            ["bed", "nozzle", "bed"]
        );
    }
}
