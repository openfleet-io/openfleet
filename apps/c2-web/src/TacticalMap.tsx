import { useEffect, useMemo, useRef } from 'react';
import maplibregl from 'maplibre-gl';
import { PMTiles, Protocol, TileType } from 'pmtiles';
import { MapboxOverlay } from '@deck.gl/mapbox';
import { PathLayer, PolygonLayer, ScatterplotLayer, TextLayer } from '@deck.gl/layers';
import { Entity, FLIGHT_MODE_LABELS, MeshTopology, MissionAreaDto, StationPresence } from './types';

export type BasemapMode = 'satellite' | 'offline_grid' | 'pmtiles';

interface TacticalMapProps {
  origin: [number, number];
  baseId: string;
  stations?: StationPresence[];
  basemapMode: BasemapMode;
  pmtilesUrl?: string | null;
  drones: Entity[];
  tracks: Entity[];
  geoShapes: Entity[];
  airTraffic: Entity[];
  trails: Record<string, [number, number, number][]>;
  activeMission?: MissionAreaDto | null;
  topology?: MeshTopology;
  rfRangeM: number;
  killedDrones: string[];
  draftPolygon: [number, number][];
  drawMode: 'none' | 'search' | 'patrol' | 'nfz';
  selectedDroneId: string | null;
  onMapClick: (lngLat: [number, number]) => void;
  onSelectDrone: (id: string) => void;
}

let pmtilesProtocolRegistered = false;
function ensurePmtilesProtocol() {
  if (pmtilesProtocolRegistered) return;
  const protocol = new Protocol();
  maplibregl.addProtocol('pmtiles', protocol.tile);
  pmtilesProtocolRegistered = true;
}

const OFFLINE_GRID_STYLE: maplibregl.StyleSpecification = {
  version: 8,
  name: 'OpenFleet Air-Gapped Tactical Grid',
  sources: {},
  layers: [
    {
      id: 'offline-bg',
      type: 'background',
      paint: { 'background-color': '#090e17' },
    },
  ],
};

const DARK_TACTICAL_STYLE: maplibregl.StyleSpecification = {
  version: 8,
  name: 'OpenFleet Dark Tactical',
  sources: {
    'esri-satellite': {
      type: 'raster',
      tiles: [
        'https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}',
      ],
      tileSize: 256,
      attribution: 'Esri World Imagery',
    },
  },
  layers: [
    {
      id: 'offline-bg',
      type: 'background',
      paint: { 'background-color': '#090e17' },
    },
    {
      id: 'satellite-tactical-layer',
      type: 'raster',
      source: 'esri-satellite',
      paint: {
        'raster-opacity': 0.52,
        'raster-saturation': -0.65,
        'raster-brightness-max': 0.55,
        'raster-contrast': 0.15,
      },
    },
  ],
};

async function buildPmtilesStyle(pmtilesUrl: string): Promise<maplibregl.StyleSpecification> {
  const archive = new PMTiles(pmtilesUrl);
  const header = await archive.getHeader();
  const isVector = header.tileType === TileType.Mvt;

  if (!isVector) {
    return {
      version: 8,
      name: 'OpenFleet Offline PMTiles Raster',
      sources: {
        'local-pmtiles': {
          type: 'raster',
          url: `pmtiles://${pmtilesUrl}`,
          tileSize: 256,
        },
      },
      layers: [
        { id: 'offline-bg', type: 'background', paint: { 'background-color': '#090e17' } },
        {
          id: 'pmtiles-raster',
          type: 'raster',
          source: 'local-pmtiles',
          paint: {
            'raster-opacity': 0.7,
            'raster-saturation': -0.45,
            'raster-brightness-max': 0.65,
          },
        },
      ],
    };
  }

  const meta = (await archive.getMetadata()) as { vector_layers?: { id: string }[] } | null;
  const layerIds = (meta?.vector_layers ?? []).map((l) => l.id);
  const layers: maplibregl.LayerSpecification[] = [
    { id: 'offline-bg', type: 'background', paint: { 'background-color': '#090e17' } },
  ];

  for (const id of layerIds) {
    const low = id.toLowerCase();
    if (low.includes('water')) {
      layers.push({
        id: `pm-${id}`,
        type: 'fill',
        source: 'local-pmtiles',
        'source-layer': id,
        paint: { 'fill-color': '#0f2942', 'fill-opacity': 0.85 },
      });
    } else if (low.includes('land') || low.includes('earth') || low.includes('park')) {
      layers.push({
        id: `pm-${id}`,
        type: 'fill',
        source: 'local-pmtiles',
        'source-layer': id,
        paint: { 'fill-color': '#111827', 'fill-opacity': 0.7 },
      });
    } else if (low.includes('build')) {
      layers.push({
        id: `pm-${id}`,
        type: 'fill',
        source: 'local-pmtiles',
        'source-layer': id,
        paint: { 'fill-color': '#1e293b', 'fill-outline-color': '#334155', 'fill-opacity': 0.75 },
      });
    } else if (low.includes('road') || low.includes('transport') || low.includes('boundar')) {
      layers.push({
        id: `pm-${id}`,
        type: 'line',
        source: 'local-pmtiles',
        'source-layer': id,
        paint: { 'line-color': '#334155', 'line-width': 1.2 },
      });
    }
  }

  if (layers.length === 1 && layerIds.length > 0) {
    layers.push({
      id: 'pm-fallback-line',
      type: 'line',
      source: 'local-pmtiles',
      'source-layer': layerIds[0],
      paint: { 'line-color': '#334155', 'line-width': 1 },
    });
  }

  return {
    version: 8,
    name: 'OpenFleet Offline PMTiles Vector',
    sources: {
      'local-pmtiles': {
        type: 'vector',
        url: `pmtiles://${pmtilesUrl}`,
      },
    },
    layers,
  };
}

function droneColor(mode: number, killed: boolean, disconnected: boolean): [number, number, number, number] {
  if (killed) return [220, 38, 38, 255]; // red failed
  if (disconnected) return [244, 63, 94, 230]; // rose buffering
  switch (mode) {
    case 5: // SEARCH
    case 6: // PATROL
      return [34, 211, 238, 255]; // cyan
    case 7: // TRACK_LOITER
      return [249, 115, 22, 255]; // tactical orange
    case 8: // COMMS_RELAY
      return [217, 70, 239, 255]; // magenta airborne relay
    case 9: // POP_UP_SYNC
      return [59, 130, 246, 255]; // electric blue pop-up
    case 10: // PERCH_STARE
      return [168, 85, 247, 255]; // purple sentinel
    case 11: // RTB
      return [250, 204, 21, 255]; // amber
    case 13: // EMERGENCY
      return [239, 68, 68, 255]; // red
    default:
      return [148, 163, 184, 255]; // slate
  }
}

export default function TacticalMap({
  origin,
  baseId,
  stations,
  basemapMode,
  pmtilesUrl,
  drones,
  tracks,
  geoShapes,
  airTraffic,
  trails,
  activeMission,
  topology,
  rfRangeM,
  killedDrones,
  draftPolygon,
  drawMode,
  selectedDroneId,
  onMapClick,
  onSelectDrone,
}: TacticalMapProps) {
  const containerRef = useRef<HTMLDivElement | null>(null);
  const mapRef = useRef<maplibregl.Map | null>(null);
  const overlayRef = useRef<MapboxOverlay | null>(null);
  const onMapClickRef = useRef(onMapClick);
  const initialOriginRef = useRef(origin);
  const lastOriginRef = useRef<[number, number]>(origin);

  useEffect(() => {
    onMapClickRef.current = onMapClick;
  }, [onMapClick]);

  // Offline-safe tactical 100m grid + per-station RF direct range rings.
  const { gridLines, rfRings, stationMarkers } = useMemo(() => {
    const [lon0, lat0] = origin;
    const mPerDegLat = 111_320;
    const mPerDegLon = 111_320 * Math.cos((lat0 * Math.PI) / 180);
    const lines: { path: [number, number][] }[] = [];
    for (let m = -500; m <= 500; m += 100) {
      const dLat = m / mPerDegLat;
      const dLon = m / mPerDegLon;
      lines.push({
        path: [
          [lon0 - 500 / mPerDegLon, lat0 + dLat],
          [lon0 + 500 / mPerDegLon, lat0 + dLat],
        ],
      });
      lines.push({
        path: [
          [lon0 + dLon, lat0 - 500 / mPerDegLat],
          [lon0 + dLon, lat0 + 500 / mPerDegLat],
        ],
      });
    }

    const effectiveStations =
      stations && stations.length > 0
        ? stations
        : [
            {
              station_id: baseId,
              label: baseId.toUpperCase(),
              role: 'PRIMARY',
              lease_epoch: 1,
              pos_wgs: [lon0, lat0, 0] as [number, number, number],
              pos_enu: [0, 0, 0] as [number, number, number],
              rf_range_m: rfRangeM,
              last_seen_ms: 0,
            },
          ];

    const rings = effectiveStations.map((st) => {
      const [sLon, sLat] = st.pos_wgs;
      const sMPerDegLon = 111_320 * Math.cos((sLat * Math.PI) / 180);
      const radius = st.rf_range_m > 0 ? st.rf_range_m : rfRangeM;
      const ring: [number, number][] = [];
      for (let i = 0; i <= 64; i++) {
        const a = (i / 64) * Math.PI * 2;
        ring.push([
          sLon + (radius * Math.cos(a)) / sMPerDegLon,
          sLat + (radius * Math.sin(a)) / mPerDegLat,
        ]);
      }
      return { path: ring, primary: st.role === 'PRIMARY' || st.station_id === baseId };
    });

    const markers = effectiveStations.map((st) => {
      const primary = st.station_id === baseId || st.role === 'PRIMARY';
      return {
        pos: [st.pos_wgs[0], st.pos_wgs[1], 3] as [number, number, number],
        label: `${st.label}${effectiveStations.length > 1 ? (primary ? ' · CMD' : ' · OBS') : ''}`,
        primary,
      };
    });

    return { gridLines: lines, rfRings: rings, stationMarkers: markers };
  }, [origin, rfRangeM, stations, baseId]);

  useEffect(() => {
    if (!containerRef.current || mapRef.current) return;
    ensurePmtilesProtocol();
    const [initLon, initLat] = initialOriginRef.current;

    const map = new maplibregl.Map({
      container: containerRef.current,
      style: DARK_TACTICAL_STYLE,
      center: [initLon + 0.0008, initLat + 0.0014],
      zoom: 15.5,
      pitch: 42,
      bearing: -12,
    });

    map.addControl(new maplibregl.NavigationControl({ visualizePitch: true }), 'bottom-right');

    const overlay = new MapboxOverlay({ interleaved: false, layers: [] });
    map.addControl(overlay as unknown as maplibregl.IControl);

    map.on('click', (ev) => {
      onMapClickRef.current([ev.lngLat.lng, ev.lngLat.lat]);
    });

    mapRef.current = map;
    overlayRef.current = overlay;

    return () => {
      map.remove();
      mapRef.current = null;
      overlayRef.current = null;
    };
  }, []);

  useEffect(() => {
    const map = mapRef.current;
    if (!map) return;
    let cancelled = false;

    if (basemapMode === 'offline_grid') {
      map.setStyle(OFFLINE_GRID_STYLE);
    } else if (basemapMode === 'pmtiles' && pmtilesUrl) {
      buildPmtilesStyle(pmtilesUrl)
        .then((style) => {
          if (!cancelled) map.setStyle(style);
        })
        .catch(() => {
          if (!cancelled) map.setStyle(OFFLINE_GRID_STYLE);
        });
    } else {
      map.setStyle(DARK_TACTICAL_STYLE);
    }
    return () => {
      cancelled = true;
    };
  }, [basemapMode, pmtilesUrl]);

  useEffect(() => {
    const map = mapRef.current;
    if (!map) return;
    const [prevLon, prevLat] = lastOriginRef.current;
    if (Math.hypot(origin[0] - prevLon, origin[1] - prevLat) > 0.005) {
      lastOriginRef.current = origin;
      map.flyTo({ center: [origin[0] + 0.0008, origin[1] + 0.0014], zoom: 15.2, duration: 900 });
    }
  }, [origin]);

  useEffect(() => {
    if (containerRef.current) {
      containerRef.current.style.cursor = drawMode === 'none' ? 'grab' : 'crosshair';
    }
  }, [drawMode]);

  useEffect(() => {
    const overlay = overlayRef.current;
    if (!overlay) return;

    const killedSet = new Set(killedDrones);

    const footprintData = drones
      .filter(
        (d) =>
          !killedSet.has(d.id) &&
          d.sensor_footprint &&
          d.sensor_footprint.ground_corners.length >= 3
      )
      .map((d) => ({
        id: d.id,
        mode: d.flight_status?.mode ?? 0,
        polygon: d.sensor_footprint!.ground_corners.map(
          (c) => [c.lon_deg, c.lat_deg] as [number, number]
        ),
      }));

    const plannedRoutes = drones
      .filter((d) => !killedSet.has(d.id) && d.mission_task && d.mission_task.waypoints.length >= 2)
      .map((d) => ({
        id: d.id,
        path: d.mission_task!.waypoints.map(
          (w) => [w.lon_deg, w.lat_deg, w.alt_rel_m] as [number, number, number]
        ),
      }));

    const trailData = Object.entries(trails)
      .filter(([, pts]) => pts.length >= 2)
      .map(([id, path]) => ({ id, path }));

    const meshEdges = (topology?.edges ?? []).map((e) => ({
      path: [e.from_pos, e.to_pos] as [number, number, number][],
      kind: e.kind,
    }));

    const dronePoints = drones
      .filter((d) => d.pose?.global)
      .map((d) => {
        const killed = killedSet.has(d.id);
        const nodeConn = topology?.nodes?.[d.id];
        const disconnected = nodeConn ? !nodeConn.can_reach_base : false;
        const mode = d.flight_status?.mode ?? 0;
        const tag = killed
          ? 'FAULT / LOST'
          : disconnected
          ? 'BUFFERING'
          : FLIGHT_MODE_LABELS[mode] ?? '';
        return {
          id: d.id,
          pos: [
            d.pose!.global!.lon_deg,
            d.pose!.global!.lat_deg,
            d.pose!.global!.alt_rel_m,
          ] as [number, number, number],
          mode,
          killed,
          disconnected,
          label: `${d.id.toUpperCase()} | ${Math.round(d.pose!.global!.alt_rel_m)}m | ${tag}`,
          selected: d.id === selectedDroneId,
        };
      });

    const nowMs = Date.now();
    const trackPoints = tracks
      .filter((t) => t.pose?.global && t.track)
      .map((t) => {
        const sources = t.provenance?.contributing_ids?.length ?? 0;
        const stale = t.updated_hlc_ms > 0 && nowMs - t.updated_hlc_ms > 15_000;
        const srcTag = sources > 1 ? ` [${sources} src]` : '';
        return {
          id: t.id,
          pos: [t.pose!.global!.lon_deg, t.pose!.global!.lat_deg, 2] as [number, number, number],
          label: `${t.track!.classification} (${Math.round(t.track!.confidence * 100)}%)${srcTag}`,
          assigned: Boolean(t.track!.assigned_drone_id),
          stale,
        };
      });

    const keepOutPolys = geoShapes
      .filter((g) => g.geo_shape && g.geo_shape.kind === 2 && g.geo_shape.polygon.length >= 3)
      .map((g) => {
        const pts = g.geo_shape!.polygon.map(
          (p) => [p.lon_deg, p.lat_deg] as [number, number]
        );
        const cx = pts.reduce((acc, p) => acc + p[0], 0) / pts.length;
        const cy = pts.reduce((acc, p) => acc + p[1], 0) / pts.length;
        return {
          id: g.id,
          polygon: pts,
          centroid: [cx, cy, 8] as [number, number, number],
          label: `NFZ: ${g.geo_shape!.label.toUpperCase()}`,
        };
      });

    const airTrafficPoints = airTraffic
      .filter((a) => a.pose?.global && a.air_traffic)
      .map((a) => ({
        id: a.id,
        pos: [
          a.pose!.global!.lon_deg,
          a.pose!.global!.lat_deg,
          a.pose!.global!.alt_rel_m,
        ] as [number, number, number],
        label: `ADS-B ${a.air_traffic!.callsign} | ${Math.round(a.pose!.global!.alt_rel_m)}m`,
      }));

    const missionPolys: { polygon: [number, number][]; kind: string }[] = [];
    if (activeMission && activeMission.polygon.length >= 3) {
      missionPolys.push({ polygon: activeMission.polygon, kind: activeMission.kind });
    }
    if (draftPolygon.length >= 3) {
      missionPolys.push({
        polygon: draftPolygon,
        kind: drawMode === 'nfz' ? 'DRAFT_NFZ' : 'DRAFT',
      });
    }

    const layers = [
      new PathLayer({
        id: 'tactical-grid',
        data: gridLines,
        getPath: (d: { path: [number, number][] }) => d.path,
        getColor: [56, 189, 248, 26],
        getWidth: 1,
        widthUnits: 'pixels',
      }),
      new PathLayer({
        id: 'base-rf-ring',
        data: rfRings,
        getPath: (d: { path: [number, number][] }) => d.path,
        getColor: (d: { primary: boolean }) =>
          d.primary ? [16, 185, 129, 125] : [56, 189, 248, 110],
        getWidth: 1.5,
        widthUnits: 'pixels',
      }),
      new PathLayer({
        id: 'mesh-links',
        data: meshEdges,
        getPath: (d: { path: [number, number, number][] }) => d.path,
        getColor: (d: { kind: string }) =>
          d.kind === 'AIRBORNE_RELAY' ? [217, 70, 239, 220] : [52, 211, 153, 150],
        getWidth: (d: { kind: string }) => (d.kind === 'AIRBORNE_RELAY' ? 2.5 : 1.5),
        widthUnits: 'pixels',
      }),
      new ScatterplotLayer({
        id: 'base-station',
        data: stationMarkers,
        getPosition: (d: { pos: [number, number, number] }) => d.pos,
        getFillColor: (d: { primary: boolean }) =>
          d.primary ? [16, 185, 129, 255] : [56, 189, 248, 255],
        getLineColor: [255, 255, 255, 255],
        getLineWidth: 2,
        lineWidthUnits: 'pixels',
        stroked: true,
        filled: true,
        getRadius: 9,
        radiusUnits: 'pixels',
      }),
      new TextLayer({
        id: 'base-label',
        data: stationMarkers,
        getPosition: (d: { pos: [number, number, number] }) => d.pos,
        getText: (d: { label: string }) => d.label,
        getColor: (d: { primary: boolean }) =>
          d.primary ? [110, 231, 183, 255] : [125, 211, 252, 255],
        getSize: 11,
        getPixelOffset: [0, 20],
        background: true,
        getBackgroundColor: [9, 14, 23, 225],
        backgroundPadding: [5, 2],
      }),
      new PolygonLayer({
        id: 'mission-polygons',
        data: missionPolys,
        getPolygon: (d: { polygon: [number, number][] }) => d.polygon,
        getFillColor: (d: { kind: string }) =>
          d.kind === 'DRAFT_NFZ'
            ? [239, 68, 68, 55]
            : d.kind === 'DRAFT'
            ? [250, 204, 21, 35]
            : [34, 211, 238, 22],
        getLineColor: (d: { kind: string }) =>
          d.kind === 'DRAFT_NFZ'
            ? [248, 113, 113, 240]
            : d.kind === 'DRAFT'
            ? [250, 204, 21, 220]
            : [34, 211, 238, 190],
        getLineWidth: 2,
        lineWidthUnits: 'pixels',
        stroked: true,
        filled: true,
      }),
      new PolygonLayer({
        id: 'keep-out-zones',
        data: keepOutPolys,
        getPolygon: (d: { polygon: [number, number][] }) => d.polygon,
        getFillColor: [239, 68, 68, 56],
        getLineColor: [248, 113, 113, 245],
        getLineWidth: 2.5,
        lineWidthUnits: 'pixels',
        stroked: true,
        filled: true,
      }),
      new TextLayer({
        id: 'keep-out-labels',
        data: keepOutPolys,
        getPosition: (d: { centroid: [number, number, number] }) => d.centroid,
        getText: (d: { label: string }) => d.label,
        getColor: [254, 202, 202, 255],
        getSize: 11,
        background: true,
        getBackgroundColor: [127, 29, 29, 220],
        backgroundPadding: [6, 3],
      }),
      new ScatterplotLayer({
        id: 'draft-vertices',
        data: draftPolygon.map((p, i) => ({ pos: p, i })),
        getPosition: (d: { pos: [number, number] }) => d.pos,
        getFillColor: drawMode === 'nfz' ? [248, 113, 113, 255] : [250, 204, 21, 255],
        getRadius: 5,
        radiusUnits: 'pixels',
      }),
      new PolygonLayer({
        id: 'sensor-footprints',
        data: footprintData,
        getPolygon: (d: { polygon: [number, number][] }) => d.polygon,
        getFillColor: (d: { mode: number }) =>
          d.mode === 7 ? [249, 115, 22, 55] : [16, 185, 129, 45],
        getLineColor: (d: { mode: number }) =>
          d.mode === 7 ? [249, 115, 22, 190] : [52, 211, 153, 175],
        getLineWidth: 1.5,
        lineWidthUnits: 'pixels',
        stroked: true,
        filled: true,
      }),
      new PathLayer({
        id: 'planned-lanes',
        data: plannedRoutes,
        getPath: (d: { path: [number, number, number][] }) => d.path,
        getColor: [56, 189, 248, 95],
        getWidth: 1.5,
        widthUnits: 'pixels',
      }),
      new PathLayer({
        id: 'drone-trails',
        data: trailData,
        getPath: (d: { path: [number, number, number][] }) => d.path,
        getColor: [34, 211, 238, 160],
        getWidth: 2.2,
        widthUnits: 'pixels',
      }),
      new ScatterplotLayer({
        id: 'track-rings',
        data: trackPoints,
        getPosition: (d: { pos: [number, number, number] }) => d.pos,
        getFillColor: (d: { assigned: boolean; stale: boolean }) =>
          d.assigned
            ? [249, 115, 22, d.stale ? 35 : 70]
            : [239, 68, 68, d.stale ? 35 : 70],
        getLineColor: (d: { assigned: boolean; stale: boolean }) =>
          d.assigned
            ? [249, 115, 22, d.stale ? 130 : 255]
            : [239, 68, 68, d.stale ? 130 : 255],
        lineWidthUnits: 'pixels',
        getLineWidth: 2,
        stroked: true,
        filled: true,
        getRadius: 15,
        radiusUnits: 'pixels',
      }),
      new ScatterplotLayer({
        id: 'track-dots',
        data: trackPoints,
        getPosition: (d: { pos: [number, number, number] }) => d.pos,
        getFillColor: (d: { assigned: boolean; stale: boolean }) =>
          d.assigned
            ? [249, 115, 22, d.stale ? 140 : 255]
            : [239, 68, 68, d.stale ? 140 : 255],
        getRadius: 6,
        radiusUnits: 'pixels',
      }),
      new TextLayer({
        id: 'track-labels',
        data: trackPoints,
        getPosition: (d: { pos: [number, number, number] }) => d.pos,
        getText: (d: { label: string }) => d.label,
        getColor: [254, 215, 170, 255],
        getSize: 12,
        getPixelOffset: [0, 24],
        background: true,
        getBackgroundColor: [15, 23, 42, 220],
        backgroundPadding: [5, 2],
      }),
      new ScatterplotLayer({
        id: 'air-traffic-rings',
        data: airTrafficPoints,
        getPosition: (d: { pos: [number, number, number] }) => d.pos,
        getFillColor: [250, 204, 21, 65],
        getLineColor: [250, 204, 21, 255],
        lineWidthUnits: 'pixels',
        getLineWidth: 2.5,
        stroked: true,
        filled: true,
        getRadius: 13,
        radiusUnits: 'pixels',
      }),
      new TextLayer({
        id: 'air-traffic-labels',
        data: airTrafficPoints,
        getPosition: (d: { pos: [number, number, number] }) => d.pos,
        getText: (d: { label: string }) => d.label,
        getColor: [254, 240, 138, 255],
        getSize: 11,
        getPixelOffset: [0, -22],
        background: true,
        getBackgroundColor: [66, 32, 6, 230],
        backgroundPadding: [5, 2],
      }),
      new ScatterplotLayer({
        id: 'drones',
        data: dronePoints,
        pickable: true,
        onClick: (info: { object?: { id: string } }) => {
          if (info.object) onSelectDrone(info.object.id);
        },
        getPosition: (d: { pos: [number, number, number] }) => d.pos,
        getFillColor: (d: { mode: number; killed: boolean; disconnected: boolean }) =>
          droneColor(d.mode, d.killed, d.disconnected),
        getLineColor: (d: { selected: boolean }) =>
          d.selected ? [255, 255, 255, 255] : [15, 23, 42, 255],
        getLineWidth: (d: { selected: boolean }) => (d.selected ? 3 : 2),
        lineWidthUnits: 'pixels',
        stroked: true,
        filled: true,
        getRadius: (d: { selected: boolean }) => (d.selected ? 10 : 8),
        radiusUnits: 'pixels',
      }),
      new TextLayer({
        id: 'drone-labels',
        data: dronePoints,
        getPosition: (d: { pos: [number, number, number] }) => d.pos,
        getText: (d: { label: string }) => d.label,
        getColor: [226, 232, 240, 255],
        getSize: 11,
        getPixelOffset: [0, -20],
        background: true,
        getBackgroundColor: [9, 14, 23, 225],
        backgroundPadding: [5, 2],
      }),
    ];

    overlay.setProps({ layers });
  }, [
    drones,
    tracks,
    geoShapes,
    airTraffic,
    trails,
    activeMission,
    topology,
    killedDrones,
    draftPolygon,
    drawMode,
    selectedDroneId,
    gridLines,
    rfRings,
    stationMarkers,
    onSelectDrone,
  ]);

  return <div ref={containerRef} className="map-canvas" />;
}
