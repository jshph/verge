//! verge: Fast G-code safety linter, OrcaSlicer/PrusaSlicer post-processor, and semantic toolpath compiler for 3D printing.

pub mod bgcode;
pub mod compiler;
#[cfg(feature = "gym")]
pub mod env;
pub mod geometry;
pub mod ir;
pub mod kinematics;
pub mod lifter;
pub mod machine;
pub mod patch;
#[cfg(feature = "preview")]
pub mod preview;
pub mod verifier;
