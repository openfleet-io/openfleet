"""Example OpenFleet Python Plugin: monitors fleet state & prints ATAK CoT feed."""

from openfleet_sdk import OpenFleetClient


def main() -> None:
    client = OpenFleetClient("http://127.0.0.1:8080")
    drones = client.list_drones()
    print(f"Connected to OpenFleet C2: {len(drones)} aircraft online")
    for d in drones:
        print(
            f"  {d.id:8s} | alt={d.alt_m:4.0f}m | batt={d.battery_pct:4.1f}% | "
            f"time_to_rtb={d.time_to_rtb_s/60.0:4.1f}m"
        )

    cot = client.export_atak_cot()
    print(f"\nATAK Cursor-on-Target feed ({len(cot)} bytes preview):\n{cot[:320]}...")


if __name__ == "__main__":
    main()
