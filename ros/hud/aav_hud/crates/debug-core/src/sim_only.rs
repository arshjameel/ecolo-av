//! Whether a screen may ask for something: only in the simulator.
//!
//! The developer window's goals, e-stop and goal cancel go out only when `/system/source`
//! has been heard and every sensor it lists is simulated. Until 3 Dec this was the gate on
//! the debug HUD's key 1 and the developer window's SWAP, which swapped `aav_track`'s
//! follower live; both went with it.

use hud_core::origin::{Origin, Origins};
use thiserror::Error;

/// Why a command isn't asked for.
#[derive(Debug, Clone, PartialEq, Eq, Error)]
pub enum Refused {
    /// `/system/source` hasn't been heard.
    #[error("no /system/source yet: only in the simulator")]
    NoSource,
    /// Some data isn't simulated: what it is.
    #[error("{0} data: only in the simulator")]
    NotSim(&'static str),
}

/// Whether a command may be asked for: only when `/system/source` has been heard and every
/// sensor it lists is simulated.
///
/// # Errors
///
/// [`Refused`] with no `/system/source` yet, or any sensor not simulated.
pub fn allowed(origins: &Origins) -> Result<(), Refused> {
    let mut entries = origins.entries().peekable();
    if entries.peek().is_none() {
        return Err(Refused::NoSource);
    }
    match entries.map(|e| e.origin).find(|&o| o != Origin::Sim) {
        Some(other) => Err(Refused::NotSim(other.tag())),
        None => Ok(()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hud_core::origin::{Announcement, Entry};

    fn origins(list: &[Origin]) -> Origins {
        let mut o = Origins::default();
        o.apply(Announcement {
            announcer: "ravensim".into(),
            entries: list
                .iter()
                .enumerate()
                .map(|(i, &origin)| Entry {
                    name: format!("s{i}"),
                    topic: format!("/t{i}"),
                    origin,
                })
                .collect(),
        });
        o
    }

    #[test]
    fn only_the_simulator_may_ask() {
        assert_eq!(allowed(&Origins::default()), Err(Refused::NoSource));
        assert_eq!(allowed(&origins(&[Origin::Sim, Origin::Sim])), Ok(()));
        assert_eq!(
            allowed(&origins(&[Origin::Sim, Origin::Real])),
            Err(Refused::NotSim("REAL"))
        );
        assert!(allowed(&origins(&[Origin::Bench])).is_err());
    }
}
