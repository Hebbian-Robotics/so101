pub mod config;
#[cfg(feature = "host")]
pub mod driver;
mod plant;
#[cfg(feature = "host")]
mod profile;
#[cfg(feature = "host")]
pub mod registration;
#[cfg(feature = "host")]
pub mod replay;
#[cfg(feature = "host")]
pub mod selection;

pub use config::FEETECH_BACKEND_NAME;
pub use hebbian_so101::driver::SerialTransport;
#[cfg(feature = "host")]
pub use hebbian_so101::{SO101_JOINT_NAMES, calibration, discovery, registry, settings, setup};
pub use plant::open_uart_plant;
#[cfg(feature = "host")]
pub use profile::So101Profile;
