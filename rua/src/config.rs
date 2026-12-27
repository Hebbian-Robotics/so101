use anyhow::{Context, ensure};
use hebbian_rua_controller::config::{ControllerConfig, ControllerConfigInput};
use hebbian_so101::config::FeetechConfig;
use serde::Deserialize;

pub const FEETECH_BACKEND_NAME: &str = "feetech";

pub fn settings(input: &ControllerConfigInput) -> anyhow::Result<FeetechConfig> {
    let backend = input
        .backend
        .as_ref()
        .filter(|backend| backend.name == FEETECH_BACKEND_NAME)
        .context("This command needs a Feetech backend")?;
    FeetechConfig::deserialize(&backend.settings).context("Invalid Feetech settings")
}

pub(super) fn feetech_settings(config: &ControllerConfig) -> anyhow::Result<FeetechConfig> {
    let bus = settings(config)?;
    ensure!(
        config.enable_checks.is_some(),
        "A Feetech arm requires enable checks"
    );
    ensure!(
        bus.joints.len() == config.joint_count,
        "The Feetech bus needs one motor per joint"
    );
    Ok(bus)
}

pub(super) fn uart_settings(config: &ControllerConfig) -> anyhow::Result<FeetechConfig> {
    let bus = feetech_settings(config)?;
    bus.validate_motor_configuration()?;
    Ok(bus)
}
