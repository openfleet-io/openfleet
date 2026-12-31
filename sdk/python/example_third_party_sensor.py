"""
Example 3rd-Party Integration Plugin (Lattice Open SDK Pattern)

Demonstrates injecting external non-drone Entities into OpenFleet in ~20 lines:
1. A Keep-Out No-Fly Zone (Helipad NFZ) synced live into every drone's SafetyGuard.
2. A crewed ADS-B helicopter contact rendered live on the Tactical C2 Map.
3. Filtering the live Entity Store by component type.
"""

from openfleet_sdk import OpenFleetClient


def main() -> None:
    client = OpenFleetClient("http://127.0.0.1:8080")

    nfz = client.publish_no_fly_zone(
        label="Helipad NFZ (External UTM)",
        polygon=[
            (-122.1686, 37.4288),
            (-122.1674, 37.4288),
            (-122.1674, 37.4297),
            (-122.1686, 37.4297),
        ],
    )
    print("Published Keep-Out GeoShape:", nfz)

    heli = client.publish_air_traffic(
        icao_hex="A4C91F",
        callsign="MEDEVAC-1 (ADS-B)",
        lon_deg=-122.1680,
        lat_deg=37.4293,
        alt_rel_m=95.0,
    )
    print("Published ADS-B AirTraffic:", heli)

    shapes = client.query_entities(component="geoshape")
    traffic = client.query_entities(component="air_traffic")
    print(f"Verified via filtered query: {len(shapes)} geoshape(s), {len(traffic)} air_traffic contact(s)")


if __name__ == "__main__":
    main()
