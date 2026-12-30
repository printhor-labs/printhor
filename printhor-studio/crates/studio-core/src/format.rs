//! Numbers as text: the values of the parameters, the words of the G-code and the figures of the UI

/// A number with at most `decimals` decimals: no exponent, no trailing zeros, never `-0`
pub fn trimmed(value: f64, decimals: usize) -> String {
    let text = format!("{value:.decimals$}");
    let text = match text.contains('.') {
        true => text.trim_end_matches('0').trim_end_matches('.'),
        false => text.as_str(),
    };
    if text == "-0" { "0".to_string() } else { text.to_string() }
}

/// A number with 4 significant digits (at most 6 decimals), no trailing zeros (`26.95`, `1.188`,
/// `0.03713`, `2`)
pub fn significant(value: f64) -> String {
    let magnitude = if value > 0.0 { value.log10().floor() } else { 0.0 };
    trimmed(value, (3.0 - magnitude).clamp(0.0, 6.0) as usize)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn trimmed_numbers() {
        assert_eq!(trimmed(1.5, 4), "1.5");
        assert_eq!(trimmed(2.0, 3), "2");
        assert_eq!(trimmed(0.12345, 4), "0.1235");
        assert_eq!(trimmed(-0.00001, 4), "0");
        assert_eq!(trimmed(-0.004, 2), "0");
        assert_eq!(trimmed(-1.26, 1), "-1.3");
        assert_eq!(trimmed(12.04, 1), "12");
        // No decimals: the zeros of the integer stay
        assert_eq!(trimmed(100.0, 0), "100");
        assert_eq!(trimmed(-0.2, 0), "0");
        assert_eq!(trimmed(1e-7, 6), "0");
    }

    #[test]
    fn significant_digits() {
        assert_eq!(significant(26.95), "26.95");
        assert_eq!(significant(1.18812), "1.188");
        assert_eq!(significant(0.037134), "0.03713");
        assert_eq!(significant(2.0), "2");
        assert_eq!(significant(1200.0), "1200");
        assert_eq!(significant(0.0), "0");
    }
}
