use fleet_proto::NavSource;

/// Monitors GNSS integrity (SNR / EKF2 velocity innovation / spoofing divergence)
/// and manages automatic failover: GPS_STD -> VIO_OPTICAL -> TERRAIN_MATCHED (TRN).
#[derive(Debug, Clone)]
pub struct NavSupervisor {
    source: NavSource,
    position_std_m: f64,
    jam_ticks: u32,
    clean_ticks: u32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NavTransition {
    None,
    FailoverToVio,
    TrnFixLocked,
    RecoveredToGps,
}

impl Default for NavSupervisor {
    fn default() -> Self {
        Self {
            source: NavSource::GpsStd,
            position_std_m: 0.6,
            jam_ticks: 0,
            clean_ticks: 0,
        }
    }
}

impl NavSupervisor {
    pub fn source(&self) -> NavSource {
        self.source
    }

    pub fn position_std_m(&self) -> f64 {
        self.position_std_m
    }

    /// Evaluates one control tick (`dt_s`) given whether GNSS is currently jammed or spoofed.
    /// Returns a transition event whenever navigation mode switches.
    pub fn evaluate(&mut self, gps_compromised: bool, dt_s: f64) -> NavTransition {
        if gps_compromised {
            self.clean_ticks = 0;
            self.jam_ticks = self.jam_ticks.saturating_add(1);

            match self.source {
                NavSource::GpsStd | NavSource::GpsRtk | NavSource::Simulated => {
                    // Detect jamming/spoofing within ~1.2s (3 ticks at 0.4s) and switch to VIO.
                    if self.jam_ticks >= 3 {
                        self.source = NavSource::VioOptical;
                        self.position_std_m = 1.4;
                        return NavTransition::FailoverToVio;
                    }
                    self.position_std_m = (self.position_std_m + 1.8 * dt_s).min(6.0);
                    NavTransition::None
                }
                NavSource::VioOptical => {
                    // Slow VIO odometry drift until Terrain-Relative Navigation snaps an offline tile fix.
                    self.position_std_m += 0.32 * dt_s;
                    if self.position_std_m >= 3.2 {
                        self.source = NavSource::TerrainMatched;
                        self.position_std_m = 1.3;
                        return NavTransition::TrnFixLocked;
                    }
                    NavTransition::None
                }
                NavSource::TerrainMatched => {
                    // Periodic TRN satellite-tile matching bounds drift tightly around 1.2-1.8m.
                    self.position_std_m = (self.position_std_m + 0.08 * dt_s).min(1.8);
                    if self.position_std_m >= 1.75 {
                        self.position_std_m = 1.25;
                    }
                    NavTransition::None
                }
                _ => {
                    self.source = NavSource::VioOptical;
                    self.position_std_m = 1.6;
                    NavTransition::FailoverToVio
                }
            }
        } else {
            self.jam_ticks = 0;
            self.clean_ticks = self.clean_ticks.saturating_add(1);
            if self.source != NavSource::GpsStd && self.clean_ticks >= 4 {
                self.source = NavSource::GpsStd;
                self.position_std_m = 0.6;
                return NavTransition::RecoveredToGps;
            }
            if self.source == NavSource::GpsStd {
                self.position_std_m = 0.6;
            }
            NavTransition::None
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nav_supervisor_detects_jamming_fails_over_to_vio_then_trn_and_recovers() {
        let mut sup = NavSupervisor::default();
        assert_eq!(sup.source(), NavSource::GpsStd);

        // Inject GPS jamming: within 3 ticks (<2s) switches to VIO_OPTICAL.
        let mut saw_vio = false;
        let mut saw_trn = false;
        for _ in 0..25 {
            match sup.evaluate(true, 0.4) {
                NavTransition::FailoverToVio => saw_vio = true,
                NavTransition::TrnFixLocked => saw_trn = true,
                _ => {}
            }
        }
        assert!(saw_vio, "expected automatic failover to VIO_OPTICAL");
        assert!(saw_trn, "expected Terrain-Relative Navigation fix lock");
        assert_eq!(sup.source(), NavSource::TerrainMatched);
        assert!(
            sup.position_std_m() < 2.0,
            "TRN must bound position uncertainty"
        );

        // Clear jamming: after consistency check, cleanly returns to GPS_STD.
        let mut recovered = false;
        for _ in 0..6 {
            if sup.evaluate(false, 0.4) == NavTransition::RecoveredToGps {
                recovered = true;
            }
        }
        assert!(recovered);
        assert_eq!(sup.source(), NavSource::GpsStd);
    }
}
