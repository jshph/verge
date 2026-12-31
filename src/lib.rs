//! verge: Fast G-code safety linter, OrcaSlicer/PrusaSlicer post-processor, and semantic toolpath compiler for 3D printing.

pub mod bgcode;
pub mod compiler;
pub mod conformal;
pub mod conformal_patterns;
#[cfg(feature = "gym")]
pub mod env;
pub mod geometry;
pub mod ir;
pub mod kinematics;
pub mod lifter;
pub mod machine;
pub mod paint;
pub mod patch;
pub mod verifier;
