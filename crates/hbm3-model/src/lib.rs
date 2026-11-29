//! HBM3 command model and digital simulation primitives; see the support matrix for limits.
// Production code only (tests may assert by panicking): no unwrap, no
// signed/unsigned reinterpretation, no printing from the library. Narrowing
// casts are checked in the core modules, where they meet time arithmetic;
// elsewhere they narrow bounded indices and bit fields.
#![warn(
    clippy::unwrap_used,
    clippy::cast_possible_wrap,
    clippy::cast_sign_loss,
    clippy::print_stdout,
    clippy::print_stderr
)]
pub mod act;
pub mod sim;
pub mod types;
pub type Result<T> = std::result::Result<T, String>;
pub mod boundary;
pub mod ca_parity;
pub mod clock;
pub mod clock_edges;
mod column_plan;
pub mod config;
pub mod contracts;
pub mod data_parity;
pub mod data_trust;
mod dbi;
pub mod decision;
pub mod device;
pub mod device_id;
pub mod duration_bounds;
pub mod ecc;
mod ecc_test;
pub mod ieee1500;
pub mod lane_repair;
pub mod lifecycle;
pub mod loopback;
pub mod memory;
pub mod pins;
pub mod refresh;
pub mod registers;
pub mod response;
pub mod rfm;
pub mod row_repair;
pub mod stack;
pub mod thermal;
pub mod timing;
mod timing_bindings;
mod transaction;
pub mod wosc;

pub mod sampling;

pub mod clocked;

pub mod act_assembler;

pub mod act_pin_session;

pub mod clock_monitor;
mod pin_power;

pub mod row_assembler;

pub mod column_assembler;

pub mod write_strobe;

pub mod read_strobe;

pub mod read_pins;
mod snapshot;

pub mod ecs;

pub mod duty_cycle;
pub mod wdqs_alignment;

/// Multi-channel pin layer, docs/architecture.md.
pub mod pin_stack;
pub mod wsp;

mod pin_initialization;
