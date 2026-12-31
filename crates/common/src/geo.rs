use fleet_proto::{LocalEnuPosition, Wgs84Position};

const EARTH_RADIUS_M: f64 = 6_378_137.0;

/// Reference origin for local East-North-Up (ENU) tangent-plane coordinates.
#[derive(Debug, Clone, Copy)]
pub struct GeoOrigin {
    pub lat_deg: f64,
    pub lon_deg: f64,
    pub alt_amsl_m: f64,
}

impl GeoOrigin {
    pub fn new(lat_deg: f64, lon_deg: f64, alt_amsl_m: f64) -> Self {
        Self {
            lat_deg,
            lon_deg,
            alt_amsl_m,
        }
    }

    pub fn enu_to_wgs84(&self, enu: &LocalEnuPosition) -> Wgs84Position {
        let lat_rad = self.lat_deg.to_radians();
        let d_lat = (enu.north_m / EARTH_RADIUS_M).to_degrees();
        let d_lon = (enu.east_m / (EARTH_RADIUS_M * lat_rad.cos().max(1e-6))).to_degrees();
        Wgs84Position {
            lat_deg: self.lat_deg + d_lat,
            lon_deg: self.lon_deg + d_lon,
            alt_amsl_m: self.alt_amsl_m + enu.up_m,
            alt_rel_m: enu.up_m,
        }
    }

    pub fn wgs84_to_enu(&self, pos: &Wgs84Position) -> LocalEnuPosition {
        let lat_rad = self.lat_deg.to_radians();
        let north_m = (pos.lat_deg - self.lat_deg).to_radians() * EARTH_RADIUS_M;
        let east_m = (pos.lon_deg - self.lon_deg).to_radians() * EARTH_RADIUS_M * lat_rad.cos();
        let up_m = pos.alt_amsl_m - self.alt_amsl_m;
        LocalEnuPosition {
            east_m,
            north_m,
            up_m,
        }
    }
}

pub fn enu_horizontal_distance_m(a: &LocalEnuPosition, b: &LocalEnuPosition) -> f64 {
    let de = b.east_m - a.east_m;
    let dn = b.north_m - a.north_m;
    (de * de + dn * dn).sqrt()
}

pub fn enu_distance_3d_m(a: &LocalEnuPosition, b: &LocalEnuPosition) -> f64 {
    let de = b.east_m - a.east_m;
    let dn = b.north_m - a.north_m;
    let du = b.up_m - a.up_m;
    (de * de + dn * dn + du * du).sqrt()
}

pub fn enu_bearing_deg(from: &LocalEnuPosition, to: &LocalEnuPosition) -> f64 {
    let de = to.east_m - from.east_m;
    let dn = to.north_m - from.north_m;
    let deg = de.atan2(dn).to_degrees();
    (deg + 360.0) % 360.0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip_enu_wgs84() {
        let origin = GeoOrigin::new(37.4275, -122.1697, 30.0);
        let enu = LocalEnuPosition {
            east_m: 150.0,
            north_m: -240.0,
            up_m: 45.0,
        };
        let wgs = origin.enu_to_wgs84(&enu);
        let back = origin.wgs84_to_enu(&wgs);
        assert!((back.east_m - enu.east_m).abs() < 1e-3);
        assert!((back.north_m - enu.north_m).abs() < 1e-3);
        assert!((back.up_m - enu.up_m).abs() < 1e-6);
    }
}
