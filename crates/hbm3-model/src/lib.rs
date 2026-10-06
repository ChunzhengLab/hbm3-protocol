//! HBM3 command model and digital simulation primitives; see the support matrix for limits.
pub mod act;
pub mod sim;
pub mod types;
pub type Result<T> = std::result::Result<T, String>;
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
pub mod ecc;
mod ecc_test;
pub mod ieee1500;
pub mod lifecycle;
pub mod memory;
pub mod pins;
pub mod lane_repair;
pub mod row_repair;
pub mod loopback;
pub mod boundary;
pub mod wosc;
pub mod duration_bounds;
pub mod refresh;
pub mod thermal;
pub mod registers;
pub mod response;
pub mod rfm;
pub mod stack;
pub mod timing;
mod timing_bindings;
mod transaction;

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

/// Multi-channel pin layer, SPEC section 4.7.
pub mod pin_stack;
pub mod wsp;

mod pin_initialization;
