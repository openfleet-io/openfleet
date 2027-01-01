# OpenFleet Tactical C2 Web UI

Offline-first tactical Ground Control Station built with **React 19**, **TypeScript**, **Vite**, **MapLibre GL**, and **Deck.gl**.

## Key Capabilities
- **14 Synchronized GPU Map Layers:** Multi-type vehicle markers (`QUAD`, `VTOL`, `FW`, `UGV`, `USV`), 200 m RF ring, green/magenta 3D relay mesh links, camera footprints, planned lanes, trails, crimson Keep-Out No-Fly Zones, amber ADS-B traffic, and fused ISR tracks with provenance.
- **Live Controls & Modals:** Configurable **`+ Vehicle`** spawner, **Multi-Domain** play, **Jammer TDOA**, **50-UAS** scale mode, **Live EO/IR Sensor Feed** synced with **MISB ST 0601.19 KLV**, **2-Way ATAK CoT**, **RFC 7946 GeoJSON** import/export, **MCAP Mission Replay** (`1x/4x/10x`), one-click **After-Action / FAA Audit Report**, and the **Offline / Local-LLM Mission Copilot**.

## Development Commands
```bash
npm install
npm run dev      # Local dev server on http://127.0.0.1:5173 (proxies /api and /ws to :8080)
npm run lint     # Strict ESLint (--max-warnings 0)
npm run build    # Type-check & production build into dist/ (served via fleet-c2-gateway --web-dir)
```

For backend flags and fleet presets, see [docs/CONFIGURATION.md](../../docs/CONFIGURATION.md).
