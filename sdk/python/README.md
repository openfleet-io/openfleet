# OpenFleet Python Plugin SDK

Zero-dependency Python client (`openfleet_sdk.py`) for integrating third-party sensors, UTM airspace feeds, ADS-B receivers, AI target trackers, and scripted fleet behaviors with OpenFleet.

## Quick Usage

```python
from openfleet_sdk import OpenFleetClient

client = OpenFleetClient("http://127.0.0.1:8080")

# 1. Publish a dynamic Keep-Out No-Fly Zone synced to every drone's SafetyGuard
nfz = client.publish_no_fly_zone(
    label="Helipad NFZ",
    polygon=[(-122.1686, 37.4288), (-122.1674, 37.4288), (-122.1674, 37.4297), (-122.1686, 37.4297)],
)

# 2. Inject a crewed ADS-B aircraft contact onto the live C2 map
client.publish_air_traffic("A4C91F", "MEDEVAC-1", -122.1680, 37.4293, alt_rel_m=95.0)

# 3. Dispatch a declarative multi-drone task
client.dispatch_task("COMMS_RELAY")

# 4. Query entities filtered by component or delete a No-Fly Zone
shapes = client.query_entities(component="geoshape")
client.delete_entity(nfz["id"])
```

## Examples & Tests

```bash
# Run automated unit tests (uses local mock HTTP gateway, no server needed)
python -m unittest discover -s sdk/python -v

# Run against a live fleet-c2-gateway instance on 127.0.0.1:8080
python sdk/python/example_plugin.py
python sdk/python/example_third_party_sensor.py
```
