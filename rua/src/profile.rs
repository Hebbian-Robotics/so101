use anyhow::ensure;
use hebbian_rua_controller::hardware::profile::{
    DeviceBinder, EffortUnit, HardwareProfile, ProfileGroup, ProfileLayout, ResolvedHardware,
};
use hebbian_so101::calibration::lerobot_calibration_root;
use hebbian_so101::config::{FeetechConfig, load_arm_config};
use hebbian_so101::settings::FeetechSettings;

/// The Feetech section of a RUA robot profile, before resolving each arm's calibration.
#[derive(Debug, serde::Deserialize)]
#[serde(transparent)]
pub struct So101Profile(pub FeetechSettings);

impl HardwareProfile for So101Profile {
    type Driver = crate::driver::HardwarePlant;
    type Settings = FeetechConfig;

    const BIND_DEVICE: Option<DeviceBinder<Self::Settings>> = Some(crate::selection::bind_usb);

    fn validate_layout(layout: &ProfileLayout<'_>) -> anyhow::Result<()> {
        ensure!(
            layout.has_tool_frame,
            "Feetech profiles require a tool_frame"
        );
        ensure!(
            layout.effort_unit == EffortUnit::PercentOfRatedLoad,
            "Feetech effort limits must use percent_of_rated_load"
        );
        Ok(())
    }

    fn validate(&self, layout: &ProfileLayout<'_>) -> anyhow::Result<()> {
        self.0.validate_profile_mapping(
            layout.control_groups,
            layout.joint_names.len(),
            layout.has_gripper,
        )
    }

    fn resolve(
        &self,
        group: &ProfileGroup<'_>,
    ) -> anyhow::Result<ResolvedHardware<Self::Settings>> {
        let calibration_root = group
            .calibration_root
            .map_or_else(lerobot_calibration_root, std::path::Path::to_owned);
        let settings = load_arm_config(
            group.gripper_force_fraction,
            &self.0,
            group.name,
            &calibration_root,
        )?;
        Ok(ResolvedHardware {
            calibrated_limits: Some(settings.joint_limits()),
            settings,
        })
    }
}
