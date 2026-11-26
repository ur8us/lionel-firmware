//! Layered normalized min-sum decoder for binary low-density parity checks.
pub(crate) fn decode<const N: usize, const ROWS: usize, const WIDTH: usize, T>(
    mut belief: [i16; N],
    checks: &[[u8; WIDTH]; ROWS],
    mut verify: impl FnMut(&[bool; N]) -> Option<T>,
) -> Option<T> {
    let mut check_messages = [[0i16; WIDTH]; ROWS];
    for iteration in 0..=25 {
        let bits = belief.map(|value| value < 0);
        if checks.iter().all(|check| {
            !check
                .iter()
                .take_while(|&&v| v != 0)
                .fold(false, |odd, &v| odd ^ bits[usize::from(v) - 1])
        }) {
            if let Some(payload) = verify(&bits) {
                return Some(payload);
            }
        }
        if iteration == 25 {
            break;
        }
        // Layered normalized min-sum. Remove the old contribution before
        // computing the outgoing messages for this parity check.
        for (check, messages) in checks.iter().zip(&mut check_messages) {
            let mut incoming = [0i16; WIDTH];
            let mut minimum = i16::MAX;
            let mut second = i16::MAX;
            let mut minimum_index = 0;
            let mut negative = false;
            let len = check.iter().position(|&v| v == 0).unwrap_or(WIDTH);
            for edge in 0..len {
                let index = usize::from(check[edge]) - 1;
                let value = (belief[index] - messages[edge]).clamp(-1024, 1024);
                incoming[edge] = value;
                negative ^= value < 0;
                let magnitude = value.abs();
                if magnitude < minimum {
                    second = minimum;
                    minimum = magnitude;
                    minimum_index = edge;
                } else if magnitude < second {
                    second = magnitude;
                }
            }
            for edge in 0..len {
                let magnitude = if edge == minimum_index {
                    second
                } else {
                    minimum
                } * 3
                    / 4;
                let message = if negative ^ (incoming[edge] < 0) {
                    -magnitude
                } else {
                    magnitude
                };
                messages[edge] = message;
                belief[usize::from(check[edge]) - 1] = incoming[edge] + message;
            }
        }
    }
    None
}
