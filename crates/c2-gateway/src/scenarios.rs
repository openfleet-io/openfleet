use fleet_mock_sim::{FleetSpec, SimVehicleKind, SimVehicleSpec};
use serde::Serialize;

#[derive(Debug, Clone, Serialize)]
pub struct ScenarioNfzSpec {
    pub label: String,
    /// Relative ENU offsets `[east_m, north_m]` around the active mission `GeoOrigin`.
    pub polygon_enu: Vec<[f64; 2]>,
    pub min_alt_m: f64,
    pub max_alt_m: f64,
}

#[derive(Debug, Clone, Serialize)]
pub struct ScenarioProfile {
    pub id: String,
    pub name: String,
    pub category: String,
    pub description: String,
    pub wind_east_mps: f64,
    pub wind_north_mps: f64,
    pub ambient_temp_c: f64,
    pub cellular_enabled: bool,
    pub gps_jamming_enabled: bool,
    pub spawn_adsb_intruder: bool,
    pub auto_launch_search: bool,
    pub vehicles: Vec<SimVehicleSpec>,
    pub keep_out_zones: Vec<ScenarioNfzSpec>,
    /// Optional search sector polygon in relative ENU meters `[east_m, north_m]`.
    pub search_sector_enu: Vec<[f64; 2]>,
}

pub fn builtin_scenarios() -> Vec<ScenarioProfile> {
    let default_sector = vec![
        [-150.0, 90.0],
        [330.0, 90.0],
        [330.0, 355.0],
        [-150.0, 355.0],
    ];

    let default_fleet = FleetSpec::preset("default")
        .map(|f| f.vehicles)
        .unwrap_or_default();
    let mixed_fleet = FleetSpec::preset("mixed")
        .map(|f| f.vehicles)
        .unwrap_or_default();
    let maritime_fleet = FleetSpec::preset("maritime")
        .map(|f| f.vehicles)
        .unwrap_or_default();

    vec![
        ScenarioProfile {
            id: "isr-baseline".into(),
            name: "Nominal ISR Sector".into(),
            category: "BASELINE".into(),
            description: "4 staggered ISR quadrotors in nominal LTE + GNSS conditions sweeping a standard sector with moving ground targets.".into(),
            wind_east_mps: -4.5,
            wind_north_mps: -2.0,
            ambient_temp_c: 18.0,
            cellular_enabled: true,
            gps_jamming_enabled: false,
            spawn_adsb_intruder: false,
            auto_launch_search: true,
            vehicles: default_fleet,
            keep_out_zones: Vec::new(),
            search_sector_enu: default_sector.clone(),
        },
        ScenarioProfile {
            id: "contested-ew".into(),
            name: "Contested EW / DDIL Defense".into(),
            category: "DDIL / EW".into(),
            description: "Heterogeneous 6-asset Air/Ground/Maritime fleet under Cellular Blackout and active GPS jamming (VIO/TRN failover) routing around an EW hazard zone.".into(),
            wind_east_mps: -7.5,
            wind_north_mps: -3.5,
            ambient_temp_c: 14.0,
            cellular_enabled: false,
            gps_jamming_enabled: true,
            spawn_adsb_intruder: false,
            auto_launch_search: true,
            vehicles: mixed_fleet,
            keep_out_zones: vec![ScenarioNfzSpec {
                label: "EW / SAM Hazard Box".into(),
                polygon_enu: vec![[30.0, 165.0], [140.0, 165.0], [140.0, 260.0], [30.0, 260.0]],
                min_alt_m: 0.0,
                max_alt_m: 160.0,
            }],
            search_sector_enu: default_sector.clone(),
        },
        ScenarioProfile {
            id: "urban-bvlos".into(),
            name: "Urban BVLOS & FAA Part 108 DAA".into(),
            category: "BVLOS / DAA".into(),
            description: "VTOL + 3 quadrotors navigating around dual restricted hospital/stadium airspace zones while executing 3D CPA right-of-way yielding for MEDEVAC-1.".into(),
            wind_east_mps: -3.0,
            wind_north_mps: 2.0,
            ambient_temp_c: 21.0,
            cellular_enabled: true,
            gps_jamming_enabled: false,
            spawn_adsb_intruder: true,
            auto_launch_search: true,
            vehicles: vec![
                SimVehicleSpec::simple("vtol-med-1", SimVehicleKind::Vtol, -25.0, 0.0, 75.0, 94.0),
                SimVehicleSpec::simple("drone-1", SimVehicleKind::Multirotor, 0.0, 0.0, 40.0, 96.0),
                SimVehicleSpec::simple("drone-2", SimVehicleKind::Multirotor, 20.0, 0.0, 52.0, 91.0),
                SimVehicleSpec::simple("drone-3", SimVehicleKind::Multirotor, 40.0, 0.0, 62.0, 88.0),
            ],
            keep_out_zones: vec![
                ScenarioNfzSpec {
                    label: "Hospital Helipad TFR".into(),
                    polygon_enu: vec![[-70.0, 155.0], [20.0, 155.0], [20.0, 235.0], [-70.0, 235.0]],
                    min_alt_m: 0.0,
                    max_alt_m: 150.0,
                },
                ScenarioNfzSpec {
                    label: "Stadium Airspace NFZ".into(),
                    polygon_enu: vec![[175.0, 180.0], [270.0, 180.0], [270.0, 265.0], [175.0, 265.0]],
                    min_alt_m: 0.0,
                    max_alt_m: 150.0,
                },
            ],
            search_sector_enu: default_sector.clone(),
        },
        ScenarioProfile {
            id: "wildfire-sar".into(),
            name: "Wildfire / Cold Mountain SAR".into(),
            category: "SAR / WEATHER".into(),
            description: "High headwind (13 m/s) and sub-zero (-6 C) battery derating in a cellular-denied canyon with an active air-tanker retardant drop Keep-Out zone.".into(),
            wind_east_mps: -11.5,
            wind_north_mps: -6.0,
            ambient_temp_c: -6.0,
            cellular_enabled: false,
            gps_jamming_enabled: false,
            spawn_adsb_intruder: false,
            auto_launch_search: true,
            vehicles: vec![
                SimVehicleSpec::simple("vtol-sar-1", SimVehicleKind::Vtol, -30.0, 0.0, 80.0, 95.0),
                SimVehicleSpec::simple("sar-1", SimVehicleKind::Multirotor, -5.0, 0.0, 42.0, 92.0),
                SimVehicleSpec::simple("sar-2", SimVehicleKind::Multirotor, 20.0, 0.0, 54.0, 86.0),
                SimVehicleSpec::simple("sar-3", SimVehicleKind::Multirotor, 45.0, 0.0, 66.0, 89.0),
            ],
            keep_out_zones: vec![ScenarioNfzSpec {
                label: "Air-Tanker Drop Zone".into(),
                polygon_enu: vec![[60.0, 140.0], [185.0, 140.0], [185.0, 240.0], [60.0, 240.0]],
                min_alt_m: 0.0,
                max_alt_m: 180.0,
            }],
            search_sector_enu: default_sector.clone(),
        },
        ScenarioProfile {
            id: "maritime-coastal".into(),
            name: "Coastal Maritime Interdiction".into(),
            category: "MARITIME".into(),
            description: "Fixed-Wing scout, VTOL relay, and 2 Unmanned Surface Vessels (USVs) operating in offshore sea breeze with a commercial shipping lane Keep-Out zone.".into(),
            wind_east_mps: -9.0,
            wind_north_mps: 4.5,
            ambient_temp_c: 15.0,
            cellular_enabled: true,
            gps_jamming_enabled: false,
            spawn_adsb_intruder: false,
            auto_launch_search: true,
            vehicles: maritime_fleet,
            keep_out_zones: vec![ScenarioNfzSpec {
                label: "Commercial Shipping Lane".into(),
                polygon_enu: vec![[-110.0, 230.0], [80.0, 230.0], [80.0, 295.0], [-110.0, 295.0]],
                min_alt_m: 0.0,
                max_alt_m: 120.0,
            }],
            search_sector_enu: default_sector,
        },
    ]
}

pub fn find_scenario(id: &str) -> Option<ScenarioProfile> {
    builtin_scenarios()
        .into_iter()
        .find(|s| s.id.eq_ignore_ascii_case(id.trim()))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn builtin_scenarios_cover_five_distinct_profiles() {
        let all = builtin_scenarios();
        assert_eq!(all.len(), 5);
        for sc in &all {
            assert!(
                !sc.vehicles.is_empty(),
                "scenario {} has no vehicles",
                sc.id
            );
            assert!(
                sc.search_sector_enu.len() >= 3,
                "scenario {} missing search sector",
                sc.id
            );
        }
        let ew = find_scenario("contested-ew").expect("contested-ew scenario");
        assert!(!ew.cellular_enabled);
        assert!(ew.gps_jamming_enabled);
        assert!(!ew.keep_out_zones.is_empty());

        let sar = find_scenario("wildfire-sar").expect("wildfire-sar scenario");
        assert!(sar.ambient_temp_c < 0.0);
        assert!(sar.wind_east_mps.hypot(sar.wind_north_mps) > 10.0);
    }
}
