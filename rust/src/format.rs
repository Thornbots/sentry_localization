// Copyright 2026 Thornbots
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.
//! Number formats that other programs read, spelled as C and Python spell them.

fn split_exponent(text: &str) -> Option<(&str, i32)> {
    let (mantissa, exponent) = text.split_once('e')?;
    Some((mantissa, exponent.parse().ok()?))
}

fn strip_zeros(text: &str) -> &str {
    if text.contains('.') {
        text.trim_end_matches('0').trim_end_matches('.')
    } else {
        text
    }
}

/// C's `%.6g`.
pub fn general(value: f64) -> String {
    if !value.is_finite() {
        let sign = if value.is_sign_negative() { "-" } else { "" };
        return format!("{sign}{}", if value.is_nan() { "nan" } else { "inf" });
    }
    let scientific = format!("{value:.5e}");
    let Some((mantissa, exponent)) = split_exponent(&scientific) else {
        return scientific;
    };
    if (-4..6).contains(&exponent) {
        strip_zeros(&format!("{value:.*}", (5 - exponent) as usize)).into()
    } else {
        format!("{}e{exponent:+03}", strip_zeros(mantissa))
    }
}

/// Python's `repr(float)`, which always reads back as a float.
pub fn python_float(value: f64) -> String {
    let text = format!("{value:?}");
    match split_exponent(&text) {
        Some((mantissa, exponent)) => format!("{}e{exponent:+03}", strip_zeros(mantissa)),
        None => text,
    }
}

/// Python's `str(list)`.
pub fn python_list(values: &[f64]) -> String {
    let values: Vec<_> = values.iter().map(|v| python_float(*v)).collect();
    format!("[{}]", values.join(", "))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn general_matches_printf() {
        for (value, text) in [
            (0.0, "0"),
            (-0.0, "-0"),
            (0.05f32 as f64, "0.05"),
            (-1.5, "-1.5"),
            (100000.0, "100000"),
            (1e6, "1e+06"),
            (999999.5, "1e+06"),
            (100000.5, "100000"),
            (100001.5, "100002"),
            (0.0001, "0.0001"),
            (0.00001234567, "1.23457e-05"),
            (-3.0e-120, "-3e-120"),
            (1.25e100, "1.25e+100"),
            (f64::INFINITY, "inf"),
            (f64::NAN.copysign(-1.0), "-nan"),
        ] {
            assert_eq!(general(value), text);
        }
    }

    #[test]
    fn python_float_matches_repr() {
        for (value, text) in [
            (4.0, "4.0"),
            (-2.7, "-2.7"),
            (0.1 + 0.2, "0.30000000000000004"),
            (0.0001, "0.0001"),
            (0.00001, "1e-05"),
            (1.5e-7, "1.5e-07"),
            (1e15, "1000000000000000.0"),
            (1e16, "1e+16"),
            (1.5e300, "1.5e+300"),
            (-0.0, "-0.0"),
        ] {
            assert_eq!(python_float(value), text);
        }
        assert_eq!(python_list(&[1.0, -2.5]), "[1.0, -2.5]");
    }
}
