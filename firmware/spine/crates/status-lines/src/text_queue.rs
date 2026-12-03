//! The text log's one queue: every line waits here, and a few bytes a tick go out.

use crate::trickle::{Dropped, Trickle};
use crate::MAX_LINE;
use core::fmt::{self, Display, Write};

/// A short line's slot, its newline included: room for every text line but the config
/// line (the widest, `HEALTH` at its widest numbers, is about 210 bytes).
pub const SHORT_LINE: usize = 256;

/// Counts what a line would write, writing nothing.
struct Count(usize);

impl Write for Count {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        self.0 = self.0.saturating_add(s.len());
        Ok(())
    }
}

/// The text log's lines on a slow serial port (the ESP32's USB cable, 115200 baud).
///
/// Every line waits its turn here: none is printed at once. Each tick [`drain`] hands
/// out at most the tick's budget of bytes, so the UART's FIFO is empty again before the
/// next tick and the print never waits (esp-println waits with interrupts off).
///
/// Two lanes, so a long line can't hold up the short ones:
///
/// | Lane | Holds | Goes out |
/// |---|---|---|
/// | short | `SHORT` lines of at most `N` bytes: the status, FSM, link, tick, health, device and event lines | first |
/// | long | `LONG` lines of at most `L` bytes: the config line (about 1 KB) | once no short line waits; then whole before any other line |
///
/// The bytes come out as one stream: a line, once started, finishes before the next one
/// starts, so no two lines ever mix. A line that finds its lane full is dropped whole and
/// counted ([`dropped`]).
///
/// [`drain`]: TextQueue::drain
/// [`dropped`]: TextQueue::dropped
#[derive(Debug)]
pub struct TextQueue<
    const SHORT: usize = 16,
    const LONG: usize = 1,
    const N: usize = SHORT_LINE,
    const L: usize = { MAX_LINE + 1 },
> {
    short: Trickle<SHORT, N>,
    long: Trickle<LONG, L>,
}

impl<const SHORT: usize, const LONG: usize, const N: usize, const L: usize>
    TextQueue<SHORT, LONG, N, L>
{
    /// An empty queue.
    #[must_use]
    pub const fn new() -> Self {
        TextQueue {
            short: Trickle::new(),
            long: Trickle::new(),
        }
    }

    /// Queue one line of text (no newline of its own): the short lane if it fits a short
    /// slot with its newline, else the long lane.
    ///
    /// # Errors
    ///
    /// [`Dropped`] if its lane is full, or it is too long even for the long lane; counted
    /// in [`dropped`](TextQueue::dropped).
    pub fn push(&mut self, text: &impl Display) -> Result<(), Dropped> {
        let mut count = Count(0);
        // Count's write_str never fails; a Display that does is dropped below.
        let _ = write!(count, "{text}");
        if count.0 < N {
            self.short.push_text(text)
        } else {
            self.long.push_text(text)
        }
    }

    /// Hand `write` at most `budget` bytes, in order; returns how many. The long line
    /// being sent finishes first; then the short lines; a long line starts only when no
    /// short line waits.
    pub fn drain(&mut self, budget: usize, mut write: impl FnMut(&[u8])) -> usize {
        let mut left = budget;
        while left > 0 {
            let lane_chunk = if self.long.in_line() || self.short.is_empty() {
                self.long.next_chunk(left)
            } else {
                self.short.next_chunk(left)
            };
            let Some(chunk) = lane_chunk else { break };
            left -= chunk.len();
            write(chunk);
        }
        budget - left
    }

    /// How many lines wait, the one being sent included.
    #[must_use]
    pub fn len(&self) -> usize {
        self.short.len() + self.long.len()
    }

    /// No line waits.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.short.is_empty() && self.long.is_empty()
    }

    /// Lines dropped since boot, both lanes.
    #[must_use]
    pub fn dropped(&self) -> u32 {
        self.short.dropped().saturating_add(self.long.dropped())
    }
}

impl<const SHORT: usize, const LONG: usize, const N: usize, const L: usize> Default
    for TextQueue<SHORT, LONG, N, L>
{
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests;
