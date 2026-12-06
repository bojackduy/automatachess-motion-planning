use crate::Cell;
use alloc::string::String;

/// Robot commands in execution order. All coordinates are square centers.
/// Each movement is a straight segment that starts and ends at rest.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(tag = "type", rename_all = "snake_case"))]
pub enum Op {
    /// Move the gantry with the magnet off.
    Travel { from: Cell, to: Cell },
    /// Turn on the magnet while stationary and wait for activation.
    MagnetOn { piece_id: String },
    /// Move the gantry and attached piece with the magnet on.
    Drag { piece_id: String, from: Cell, to: Cell },
    /// Wait for the piece to settle before switching off the magnet.
    Settle {},
    /// Turn off the magnet and wait for deactivation.
    MagnetOff {},
}
