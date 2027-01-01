import { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import {
  Activity,
  ArrowLeftRight,
  BatteryCharging,
  Compass,
  Crosshair,
  Download,
  Eye,
  FileCode2,
  FileText,
  History,
  Home,
  Layers,
  Monitor,
  Pause,
  Pentagon,
  Plane,
  Play,
  Plus,
  Radio,
  RotateCcw,
  Satellite,
  ShieldAlert,
  ShieldCheck,
  ShieldOff,
  Sparkles,
  Trash2,
  Upload,
  Video,
  Wifi,
  WifiOff,
  Wind,
  ZapOff,
} from 'lucide-react';
import DesktopProfileModal from './components/DesktopProfileModal';
import ScenariosModal from './components/ScenariosModal';
import SensorFeedModal from './components/SensorFeedModal';
import TacticalMap, { BasemapMode } from './TacticalMap';
import { DesktopStatus, desktopInvoke, isDesktopRuntime } from './desktop';
import {
  BEARER_LABELS,
  Entity,
  FLIGHT_MODE_LABELS,
  NAV_SOURCE_LABELS,
  POWER_MODE_LABELS,
  StateSnapshot,
  TASK_STATE_LABELS,
  VEHICLE_KIND_LABELS,
} from './types';

const DEFAULT_ORIGIN: [number, number] = [-122.1697, 37.4275];

// Preset ISR sector extending beyond 200m direct RF range so Cellular Blackout & Airborne Relay shine!
const DEMO_SECTOR_POLYGON: [number, number][] = [
  [-122.1714, 37.4283],
  [-122.1660, 37.4283],
  [-122.1660, 37.4307],
  [-122.1714, 37.4307],
];

interface CopilotAction {
  label: string;
  method: string;
  endpoint: string;
  body: Record<string, unknown>;
}

interface CopilotProposal {
  engine?: string;
  summary: string;
  safety_note: string;
  preview_polygon?: [number, number][] | null;
  actions: CopilotAction[];
}

interface ReplayFrameDto {
  ts_ms: number;
  entities: Entity[];
  events_count: number;
}

interface ReplayMilestoneDto {
  ts_ms: number;
  frame_idx: number;
  kind: string;
  label: string;
}

interface ReplayResponseDto {
  total_frames: number;
  started_at_ms: number;
  latest_at_ms: number;
  frames: ReplayFrameDto[];
  milestones: ReplayMilestoneDto[];
}

export default function App() {
  const [snapshot, setSnapshot] = useState<StateSnapshot | null>(null);
  const [connected, setConnected] = useState(false);
  const [trails, setTrails] = useState<Record<string, [number, number, number][]>>({});
  const [drawMode, setDrawMode] = useState<'none' | 'search' | 'patrol' | 'nfz'>('none');
  const [draftPolygon, setDraftPolygon] = useState<[number, number][]>([]);
  const [selectedDroneId, setSelectedDroneId] = useState<string | null>(null);
  const [cotXml, setCotXml] = useState<string | null>(null);
  const [klvJson, setKlvJson] = useState<string | null>(null);
  const [sensorFeedDroneId, setSensorFeedDroneId] = useState<string | null>(null);
  const [replayActive, setReplayActive] = useState(false);
  const [replayData, setReplayData] = useState<ReplayResponseDto | null>(null);
  const [replayIdx, setReplayIdx] = useState(0);
  const [replayPlaying, setReplayPlaying] = useState(false);
  const [replaySpeed, setReplaySpeed] = useState<1 | 4 | 10>(4);
  const [previewThumb, setPreviewThumb] = useState<{ id: string; label: string; src: string } | null>(null);
  const [spawnModalOpen, setSpawnModalOpen] = useState(false);
  const [spawnKind, setSpawnKind] = useState<'multirotor' | 'vtol' | 'fixed_wing' | 'ground' | 'maritime'>('vtol');
  const [spawnId, setSpawnId] = useState('vtol-1');
  const [spawnAlt, setSpawnAlt] = useState(75);
  const [spawnSpeed, setSpawnSpeed] = useState(22);
  const [spawnBattery, setSpawnBattery] = useState(95);
  const [copilotInput, setCopilotInput] = useState('');
  const [copilotProposal, setCopilotProposal] = useState<CopilotProposal | null>(null);
  const [toast, setToast] = useState<string | null>(null);
  const [apiBase, setApiBase] = useState<string>('');
  const [desktopReady, setDesktopReady] = useState<boolean>(() => !isDesktopRuntime());
  const [desktopStatus, setDesktopStatus] = useState<DesktopStatus | null>(null);
  const [desktopModalOpen, setDesktopModalOpen] = useState(false);
  const [scenariosModalOpen, setScenariosModalOpen] = useState(false);
  const [basemapMode, setBasemapMode] = useState<BasemapMode>('satellite');
  const [pmtilesUrl, setPmtilesUrl] = useState<string | null>(null);
  const [pmtilesFile, setPmtilesFile] = useState<string | null>(null);
  const toastTimerRef = useRef<number | null>(null);
  const geojsonInputRef = useRef<HTMLInputElement | null>(null);

  const apiUrl = useCallback(
    (path: string) => {
      if (path.startsWith('http://') || path.startsWith('https://')) return path;
      return `${apiBase}${path}`;
    },
    [apiBase]
  );

  const notify = useCallback((msg: string) => {
    setToast(msg);
    if (toastTimerRef.current !== null) {
      window.clearTimeout(toastTimerRef.current);
    }
    toastTimerRef.current = window.setTimeout(() => {
      setToast((curr) => (curr === msg ? null : curr));
      toastTimerRef.current = null;
    }, 3800);
  }, []);

  useEffect(() => {
    return () => {
      if (toastTimerRef.current !== null) {
        window.clearTimeout(toastTimerRef.current);
      }
    };
  }, []);

  const safeFetch = useCallback(
    async (input: string, init?: RequestInit): Promise<Response | null> => {
      try {
        return await fetch(apiUrl(input), init);
      } catch {
        notify('Gateway unreachable: check that fleet-c2-gateway is running.');
        return null;
      }
    },
    [apiUrl, notify]
  );

  // Discover managed local gateway when running inside OpenFleet Desktop (Tauri v2).
  useEffect(() => {
    if (!isDesktopRuntime()) return;
    let active = true;
    desktopInvoke<DesktopStatus>('desktop_get_status')
      .then((st) => {
        if (!active) return;
        setDesktopStatus(st);
        setApiBase(st.api_base);
        setDesktopReady(true);
      })
      .catch(() => {
        if (active) setDesktopReady(true);
      });
    return () => {
      active = false;
    };
  }, []);

  // Discover optional offline PMTiles archive served by the active gateway.
  useEffect(() => {
    if (!desktopReady) return;
    let active = true;
    fetch(apiUrl('/api/map/config'))
      .then((res) => (res.ok ? res.json() : null))
      .then((cfg: { pmtiles_available?: boolean; pmtiles_url?: string | null; pmtiles_file?: string | null } | null) => {
        if (!active || !cfg) return;
        if (cfg.pmtiles_available && cfg.pmtiles_url) {
          const fullUrl = apiBase
            ? `${apiBase}${cfg.pmtiles_url}`
            : `${window.location.origin}${cfg.pmtiles_url}`;
          setPmtilesUrl(fullUrl);
          setPmtilesFile(cfg.pmtiles_file ?? 'local.pmtiles');
          setBasemapMode('pmtiles');
        } else {
          setPmtilesUrl(null);
          setPmtilesFile(null);
        }
      })
      .catch(() => {
        // Offline or gateway starting
      });
    return () => {
      active = false;
    };
  }, [apiBase, apiUrl, desktopReady]);

  useEffect(() => {
    if (!desktopReady) return;
    let ws: WebSocket | null = null;
    let closed = false;
    let reconnectTimer: number | null = null;

    const connect = () => {
      const wsUrl = apiBase
        ? `${apiBase.replace(/^http/, 'ws')}/ws`
        : `${window.location.protocol === 'https:' ? 'wss' : 'ws'}://${window.location.host}/ws`;
      ws = new WebSocket(wsUrl);
      ws.onopen = () => setConnected(true);
      ws.onclose = () => {
        setConnected(false);
        if (!closed) {
          reconnectTimer = window.setTimeout(connect, 1500);
        }
      };
      ws.onmessage = (ev) => {
        try {
          const data: StateSnapshot = JSON.parse(ev.data);
          setSnapshot(data);
          setTrails((prev) => {
            const next = { ...prev };
            for (const e of data.entities) {
              if (e.capability && !e.track && e.pose?.global && e.flight_status?.armed) {
                const pt: [number, number, number] = [
                  e.pose.global.lon_deg,
                  e.pose.global.lat_deg,
                  e.pose.global.alt_rel_m,
                ];
                const arr = next[e.id] ? [...next[e.id], pt] : [pt];
                next[e.id] = arr.slice(-90);
              }
            }
            return next;
          });
        } catch {
          // ignore malformed frame
        }
      };
    };

    connect();
    return () => {
      closed = true;
      if (reconnectTimer) clearTimeout(reconnectTimer);
      ws?.close();
    };
  }, [apiBase, desktopReady]);

  useEffect(() => {
    if (!replayActive || !replayPlaying || !replayData || replayData.frames.length === 0) return;
    const ms = Math.max(80, Math.round(1000 / replaySpeed));
    const timer = window.setInterval(() => {
      setReplayIdx((prev) => {
        if (prev + 1 >= replayData.frames.length) {
          setReplayPlaying(false);
          return prev;
        }
        return prev + 1;
      });
    }, ms);
    return () => window.clearInterval(timer);
  }, [replayActive, replayPlaying, replaySpeed, replayData]);

  const displayedEntities = useMemo<Entity[]>(() => {
    if (replayActive && replayData && replayData.frames[replayIdx]) {
      return replayData.frames[replayIdx].entities;
    }
    return snapshot?.entities ?? [];
  }, [replayActive, replayData, replayIdx, snapshot]);

  const drones = useMemo<Entity[]>(
    () => displayedEntities.filter((e) => Boolean(e.capability) && !e.track),
    [displayedEntities]
  );

  const tracks = useMemo<Entity[]>(
    () => displayedEntities.filter((e) => Boolean(e.track)),
    [displayedEntities]
  );

  const geoShapes = useMemo<Entity[]>(
    () =>
      displayedEntities.filter(
        (e) => Boolean(e.geo_shape && e.geo_shape.kind === 2 && e.geo_shape.polygon.length >= 3)
      ),
    [displayedEntities]
  );

  const airTraffic = useMemo<Entity[]>(
    () => displayedEntities.filter((e) => Boolean(e.air_traffic && e.pose?.global)),
    [displayedEntities]
  );

  const sensorFeedDrone = useMemo<Entity | null>(
    () => (sensorFeedDroneId ? drones.find((d) => d.id === sensorFeedDroneId) ?? drones[0] ?? null : null),
    [sensorFeedDroneId, drones]
  );

  const wind = drones[0]?.kinematics;
  const origin = snapshot?.origin ?? DEFAULT_ORIGIN;
  const cellularOn = snapshot?.chaos?.cellular_enabled ?? true;
  const gpsJammed = snapshot?.chaos?.gps_jamming_enabled ?? false;
  const killedDrones = useMemo(
    () => snapshot?.chaos?.killed_drones ?? [],
    [snapshot?.chaos?.killed_drones]
  );
  const revokedDrones = useMemo(
    () => snapshot?.security?.revoked_drones ?? [],
    [snapshot?.security?.revoked_drones]
  );
  const inactiveOnMap = useMemo(
    () => Array.from(new Set([...killedDrones, ...revokedDrones])),
    [killedDrones, revokedDrones]
  );
  const activeBase = snapshot?.base_id ?? 'base-alpha';
  const observerMode = snapshot?.observer_mode ?? false;
  const stations = snapshot?.stations ?? [];
  const nextBase = activeBase === 'base-alpha' ? 'base-bravo' : 'base-alpha';

  const handleMapClick = useCallback(
    (lngLat: [number, number]) => {
      if (drawMode === 'none') return;
      setDraftPolygon((prev) => [...prev, lngLat]);
    },
    [drawMode]
  );

  const launchPolygonMission = async (kind: 'search' | 'patrol' | 'nfz', polygon: [number, number][]) => {
    if (polygon.length < 3) {
      notify('Click at least 3 points on the map to define an area.');
      return;
    }
    if (kind === 'nfz') {
      const nfzIndex = geoShapes.length + 1;
      const res = await safeFetch('/api/entities/publish', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({
          source_sensor: activeBase,
          geo_shape: {
            kind: 'KEEP_OUT',
            label: `Keep-Out NFZ #${nfzIndex}`,
            polygon,
            min_alt_m: 0,
            max_alt_m: 150,
          },
        }),
      });
      if (!res) return;
      if (res.ok) {
        notify(`Published Keep-Out No-Fly Zone #${nfzIndex} to all drones' SafetyGuards`);
        setDrawMode('none');
        setDraftPolygon([]);
      } else {
        notify(`Failed to publish No-Fly Zone: ${await res.text()}`);
      }
      return;
    }
    const res = await safeFetch(`/api/missions/${kind}`, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ polygon, lane_spacing_m: 45 }),
    });
    if (!res) return;
    if (res.ok) {
      const data = await res.json();
      notify(`Dispatched ${kind.toUpperCase()} (${data.mission_id}) to ${data.assigned_drones} drones`);
      setDrawMode('none');
      setDraftPolygon([]);
    } else {
      notify(`Mission dispatch failed: ${await res.text()}`);
    }
  };

  const deleteNoFlyZone = async (entityId: string) => {
    const res = await safeFetch(`/api/entities/${entityId}`, { method: 'DELETE' });
    if (res?.ok) {
      notify(`Cleared No-Fly Zone ${entityId}`);
    }
  };

  const sendDroneCommand = async (droneId: string, action: 'rtb' | 'hold' | 'land' | 'perch') => {
    const res = await safeFetch(`/api/drones/${droneId}/command`, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ action }),
    });
    if (res?.ok) notify(`Signed ${action.toUpperCase()} sent to ${droneId}`);
  };

  const assignTracker = async (trackId: string) => {
    const res = await safeFetch(`/api/tracks/${trackId}/assign`, { method: 'POST' });
    if (res?.ok) {
      const data = await res.json();
      notify(`Assigned ${data.assigned_drone_id} to track ${trackId}`);
    }
  };

  const toggleCellular = async () => {
    const res = await safeFetch('/api/chaos/cellular', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ enabled: !cellularOn }),
    });
    if (res?.ok) {
      notify(!cellularOn ? 'Cellular restored (LTE/5G active)' : 'CELLULAR BLACKOUT: RF Mesh & Relay mode');
    }
  };

  const toggleGpsJamming = async () => {
    const res = await safeFetch('/api/chaos/gps-jamming', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ enabled: !gpsJammed }),
    });
    if (res?.ok) {
      notify(
        !gpsJammed
          ? 'GPS JAMMING ACTIVE: NavSupervisor failing over to VIO -> Terrain-Relative Nav'
          : 'GNSS signal restored: returning to GPS_STD'
      );
    }
  };

  const toggleKillDrone = async (droneId: string) => {
    const res = await safeFetch(`/api/chaos/kill/${droneId}`, { method: 'POST' });
    if (res?.ok) {
      const data = await res.json();
      notify(
        data.killed
          ? `Fault injected on ${droneId}: surviving fleet running CBBA reallocation`
          : `${droneId} restored to mesh`
      );
    }
  };

  const toggleRevokeDrone = async (droneId: string) => {
    const res = await safeFetch(`/api/security/revoke/${droneId}`, { method: 'POST' });
    if (res?.ok) {
      const data = await res.json();
      notify(
        data.revoked
          ? `SECURITY: ${droneId} keys/certs revoked across mesh (CBBA healing triggered)`
          : `SECURITY: ${droneId} re-admitted with fresh credentials`
      );
    }
  };

  const deployRelay = async () => {
    const res = await safeFetch('/api/fleet/deploy-relay', { method: 'POST' });
    if (res?.ok) {
      const data = await res.json();
      notify(`Deploying ${data.relay_drone_id} as 88m Airborne Comms Relay`);
    }
  };

  const handoffLease = async () => {
    const res = await safeFetch('/api/bases/handoff', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ target_base_id: nextBase }),
    });
    if (res?.ok) {
      const data = await res.json();
      notify(
        `Authority Lease #${data.lease_epoch} handed off to ${data.active_base_id.toUpperCase()}${
          data.observer_mode ? ' (local station now OBSERVER)' : ''
        }`
      );
    }
  };

  const claimAuthority = async () => {
    const res = await safeFetch('/api/stations/claim', { method: 'POST' });
    if (res?.ok) {
      const data = await res.json();
      notify(`Claimed Ed25519 Authority Lease #${data.lease_epoch} (${data.active_base_id.toUpperCase()} PRIMARY)`);
    }
  };

  const toggleForwardStation = async () => {
    const res = await safeFetch('/api/stations/spawn-peer', { method: 'POST' });
    if (res?.ok) {
      const data = await res.json();
      notify(
        data.active
          ? `Deployed ${data.label} (+250m E, +200m N): Multi-Station RF roaming active`
          : `Stood down forward station ${String(data.station_id).toUpperCase()}`
      );
    }
  };

  const openCotPreview = async () => {
    const res = await safeFetch('/api/interop/cot');
    if (res?.ok) {
      setCotXml(await res.text());
    }
  };

  const openKlvPreview = async () => {
    const targetId = selectedDroneId ?? drones[0]?.id ?? 'drone-1';
    const res = await safeFetch(`/api/interop/klv/${encodeURIComponent(targetId)}`);
    if (!res) return;
    const data = await res.json();
    setKlvJson(JSON.stringify(data, null, 2));
  };

  const triggerAdsbIntruder = async () => {
    const res = await safeFetch('/api/chaos/adsb-intruder', { method: 'POST' });
    if (!res) return;
    notify('Manned helicopter MEDEVAC-1 inbound at 55m (FAA Part 108 DAA yielding active)');
  };

  const toggleMultiDomain = async () => {
    const res = await safeFetch('/api/plays/multi-domain', { method: 'POST' });
    if (!res) return;
    const data = await res.json();
    notify(
      data.active
        ? 'Multi-Domain Active: Real Fixed-Wing, VTOL, Ground UGV & Maritime USV agents live'
        : 'Multi-Domain vehicles stood down'
    );
  };

  const applySpawnKindDefaults = (
    kind: 'multirotor' | 'vtol' | 'fixed_wing' | 'ground' | 'maritime'
  ) => {
    setSpawnKind(kind);
    const defaults: Record<typeof kind, { prefix: string; alt: number; speed: number }> = {
      multirotor: { prefix: 'quad', alt: 45, speed: 12 },
      vtol: { prefix: 'vtol', alt: 75, speed: 22 },
      fixed_wing: { prefix: 'fw', alt: 95, speed: 24 },
      ground: { prefix: 'ugv', alt: 0, speed: 8 },
      maritime: { prefix: 'usv', alt: 0, speed: 10 },
    };
    const d = defaults[kind];
    setSpawnId(`${d.prefix}-${drones.length + 1}`);
    setSpawnAlt(d.alt);
    setSpawnSpeed(d.speed);
  };

  const submitSpawnVehicle = async (e: React.FormEvent) => {
    e.preventDefault();
    const res = await safeFetch('/api/fleet/spawn', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({
        id: spawnId.trim(),
        kind: spawnKind,
        home_east_m: (drones.length - 2) * 18,
        home_north_m: spawnKind === 'maritime' ? -25 : 0,
        default_alt_m: spawnKind === 'ground' || spawnKind === 'maritime' ? 0 : spawnAlt,
        cruise_speed_mps: spawnSpeed,
        initial_battery_pct: spawnBattery,
      }),
    });
    if (res?.ok) {
      const data = await res.json();
      notify(`Spawned autonomous ${spawnKind.toUpperCase()} agent: ${data.id.toUpperCase()}`);
      setSpawnModalOpen(false);
    } else if (res) {
      notify(`Spawn failed: ${await res.text()}`);
    }
  };

  const triangulateJammer = async () => {
    const res = await safeFetch('/api/plays/triangulate-jammer', { method: 'POST' });
    if (!res) return;
    if (res.ok) {
      const data = await res.json();
      notify(`TDOA Jammer Pinpointed (±${Number(data.position_std_m).toFixed(1)}m CEP) via ${data.contributors.join('+')}`);
    }
  };

  const toggleSwarmStress = async () => {
    const nextCount = drones.length >= 20 ? 0 : 50;
    const res = await safeFetch('/api/chaos/swarm-stress', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ count: nextCount }),
    });
    if (!res) return;
    notify(
      nextCount > 0
        ? '50-UAS Swarm Scale Mode active (60 FPS Deck.gl + CRDT mesh)'
        : 'Returned to 4-aircraft baseline'
    );
  };

  const injectSampleAtakMarker = async () => {
    const xml = `<events><event version="2.0" uid="tak-jtac-${Date.now().toString().slice(-4)}" type="a-h-G-E-V" time="2026-12-31T23:59:00Z" start="2026-12-31T23:59:00Z" stale="2027-01-01T00:10:00Z" how="h-g-i-g-o"><point lat="37.4294" lon="-122.1676" hae="32.0" ce="3.0" le="5.0"/><detail><contact callsign="TAK-SPOT-1"/><remarks>Inbound 2-way ATAK marker</remarks></detail></event></events>`;
    const res = await safeFetch('/api/interop/cot/ingest', {
      method: 'POST',
      headers: { 'Content-Type': 'application/xml' },
      body: xml,
    });
    if (res?.ok) {
      notify('2-Way ATAK CoT: Ingested inbound TAK-SPOT-1 marker onto live C2 map');
      setCotXml(null);
    }
  };

  const toggleMissionReplay = async () => {
    if (replayActive) {
      setReplayActive(false);
      setReplayPlaying(false);
      notify('Returned to live real-time telemetry stream');
      return;
    }
    const res = await safeFetch('/api/replay/frames');
    if (!res || !res.ok) return;
    const data: ReplayResponseDto = await res.json();
    if (data.frames.length === 0) {
      notify('No replay frames buffered yet (wait 2 seconds and retry).');
      return;
    }
    setReplayData(data);
    setReplayIdx(0);
    setReplayActive(true);
    setReplayPlaying(true);
    notify(`Loaded ${data.frames.length}s MCAP Mission Replay (${data.milestones.length} milestones)`);
  };

  const openAarReport = () => {
    window.open(apiUrl('/api/reports/aar'), '_blank', 'noopener,noreferrer');
    notify('Opened After-Action & FAA Part 108 Compliance Report');
  };

  const exportGeoJson = () => {
    window.open(apiUrl('/api/export/geojson'), '_blank', 'noopener,noreferrer');
    notify('Exported active mission, NFZs & tracks as RFC 7946 GeoJSON');
  };

  const handleImportGeoJsonFile = async (e: React.ChangeEvent<HTMLInputElement>) => {
    const file = e.target.files?.[0];
    e.target.value = '';
    if (!file) return;
    try {
      const text = await file.text();
      const parsed = JSON.parse(text);
      const res = await safeFetch('/api/import/geojson', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(parsed),
      });
      if (res?.ok) {
        const data = await res.json();
        notify(
          `GeoJSON imported: ${data.imported_nfzs} NFZ(s)${data.launched_search ? ' + Search launched' : ''}`
        );
      } else if (res) {
        notify(`GeoJSON import failed: ${await res.text()}`);
      }
    } catch {
      notify('Invalid GeoJSON file.');
    }
  };

  const draftCopilotMission = async (promptText?: string) => {
    const prompt = (promptText ?? copilotInput).trim();
    if (!prompt) return;
    setCopilotInput(prompt);
    const res = await safeFetch('/api/copilot/plan', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ prompt }),
    });
    if (res?.ok) {
      const proposal: CopilotProposal = await res.json();
      setCopilotProposal(proposal);
      if (proposal.preview_polygon) {
        setDraftPolygon(proposal.preview_polygon);
      }
    }
  };

  const approveCopilotProposal = async () => {
    if (!copilotProposal) return;
    for (const act of copilotProposal.actions) {
      await safeFetch(act.endpoint, {
        method: act.method,
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(act.body),
      });
    }
    notify(`Approved & Ed25519-signed ${copilotProposal.actions.length} Copilot action(s)`);
    setCopilotProposal(null);
    setDraftPolygon([]);
    setCopilotInput('');
  };

  const rtbAll = async () => {
    await Promise.all(drones.map((d) => sendDroneCommand(d.id, 'rtb')));
    notify('Emergency Fleet RTB dispatched to reachable aircraft');
  };

  const holdAll = async () => {
    await Promise.all(drones.map((d) => sendDroneCommand(d.id, 'hold')));
    notify('Fleet HOLD dispatched (all reachable aircraft pausing in place)');
  };

  const resetDemo = async () => {
    const res = await safeFetch('/api/demo/reset', { method: 'POST' });
    if (!res) return;
    setDrawMode('none');
    setDraftPolygon([]);
    setTrails({});
    setCopilotProposal(null);
    notify('Demo reset: chaos & NFZs cleared, fleet recalled to home docks');
  };

  const cycleBasemap = () => {
    const order: BasemapMode[] = pmtilesUrl
      ? ['pmtiles', 'offline_grid', 'satellite']
      : ['satellite', 'offline_grid'];
    const idx = order.indexOf(basemapMode);
    const next = order[(idx + 1) % order.length];
    setBasemapMode(next);
    notify(
      next === 'offline_grid'
        ? 'Basemap: 100% Air-Gapped Tactical Grid (zero internet requests)'
        : next === 'pmtiles'
        ? `Basemap: Local Offline PMTiles (${pmtilesFile ?? 'archive'})`
        : 'Basemap: Tactical Satellite Imagery'
    );
  };

  return (
    <div className="c2-root">
      <TacticalMap
        origin={origin}
        baseId={activeBase}
        stations={stations}
        basemapMode={basemapMode}
        pmtilesUrl={pmtilesUrl}
        drones={drones}
        tracks={tracks}
        geoShapes={geoShapes}
        airTraffic={airTraffic}
        trails={trails}
        activeMission={snapshot?.active_mission}
        topology={snapshot?.topology}
        rfRangeM={snapshot?.chaos?.rf_range_m ?? 200}
        killedDrones={inactiveOnMap}
        draftPolygon={draftPolygon}
        drawMode={drawMode}
        selectedDroneId={selectedDroneId}
        onMapClick={handleMapClick}
        onSelectDrone={setSelectedDroneId}
      />

      {/* Top Tactical Status Bar */}
      <header className="top-bar">
        <div className="brand">
          <img src="/favicon.svg" alt="OpenFleet" className="brand-logo" />
          <span className="brand-title">OPENFLEET C2</span>
          <span className={`pill ${observerMode ? 'pill-amber' : activeBase === 'base-alpha' ? 'pill-blue' : 'pill-purple'}`}>
            {observerMode
              ? `OBSERVER (CMD: ${activeBase.toUpperCase()})`
              : activeBase === 'base-alpha'
              ? 'BASE-ALPHA (FIELD)'
              : 'BASE-BRAVO (HQ)'}
            {stations.length > 1 ? ` · ${stations.length} STNS` : ''}
          </span>
          {observerMode ? (
            <button
              className="btn btn-compact btn-primary"
              title="Broadcast signed Ed25519 AuthorityLease (epoch + 1) to take command from remote station"
              onClick={claimAuthority}
            >
              <ShieldCheck size={12} /> Claim Command
            </button>
          ) : (
            <button
              className="btn btn-compact"
              title="Transfer Ed25519 Command Authority to Peer Geo-C2 Base"
              onClick={handoffLease}
            >
              <ArrowLeftRight size={12} /> Handoff Lease
            </button>
          )}
          <button
            className="btn btn-compact"
            title="Toggle a forward peer Ground Control Station (+250m E, +200m N) for Multi-Station RF roaming"
            onClick={toggleForwardStation}
          >
            <Radio size={12} /> {stations.length > 1 ? '2+ Stations' : '+ Station'}
          </button>
        </div>

        <div className="status-strip">
          <div className="metric" title="Pluggable End-to-End Payload Cipher + Signed Commands + Replay Guard">
            <ShieldCheck size={14} className="text-green" />
            <span>
              {(snapshot?.security?.cipher ?? 'CHACHA20-POLY1305 AEAD').toUpperCase()} · LEASE #{snapshot?.lease_epoch ?? 1}
            </span>
          </div>
          <button
            className={`metric-btn ${cellularOn ? 'metric-cell-on' : 'metric-cell-off'}`}
            onClick={toggleCellular}
            title="Toggle Cellular Blackout (DDIL Mode)"
          >
            {cellularOn ? <Wifi size={14} /> : <WifiOff size={14} />}
            <span>{cellularOn ? 'CELLULAR ON' : 'CELLULAR BLACKOUT'}</span>
          </button>
          <button
            className={`metric-btn ${gpsJammed ? 'metric-gps-jam' : 'metric-cell-on'}`}
            onClick={toggleGpsJamming}
            title="Inject Simulated GPS Jamming / Spoofing (Triggers VIO -> TRN Failover)"
          >
            <Satellite size={14} />
            <span>{gpsJammed ? 'GPS JAMMED (VIO/TRN)' : 'GNSS NOMINAL'}</span>
          </button>
          <div className="metric">
            <Radio size={14} className={connected ? 'text-green' : 'text-red'} />
            <span>{(snapshot?.topology?.edges.length ?? 0)} RF LINKS</span>
          </div>
          <div className="metric">
            <Wind size={14} />
            <span>
              {wind ? Math.hypot(wind.wind_east_mps, wind.wind_north_mps).toFixed(1) : '0.0'} m/s
            </span>
          </div>
          <div className="metric">
            <Activity size={14} />
            <span>{drones.length} UAS · {tracks.length} TRACKS</span>
          </div>
        </div>

        <div style={{ display: 'flex', gap: '6px', alignItems: 'center' }}>
          <button
            className="btn btn-secondary"
            onClick={cycleBasemap}
            title="Cycle Basemap: Satellite / Air-Gapped Offline Grid / Local PMTiles"
          >
            <Layers size={14} />{' '}
            {basemapMode === 'offline_grid'
              ? 'GRID'
              : basemapMode === 'pmtiles'
              ? 'PMTILES'
              : 'SAT'}
          </button>
          {desktopStatus && (
            <button
              className="btn btn-secondary"
              onClick={() => setDesktopModalOpen(true)}
              title="Switch Simulated Fleet, Live Hardware LAN, Keys, GeoOrigin, or Offline PMTiles"
            >
              <Monitor size={14} /> DESKTOP
            </button>
          )}
          <button
            className="btn btn-secondary"
            onClick={resetDemo}
            title="Stop mission, clear chaos & NFZs, and recall fleet to home docks"
          >
            <RotateCcw size={14} /> RESET
          </button>
          <button className="btn btn-danger" onClick={rtbAll}>
            <Home size={14} /> ALL RTB
          </button>
        </div>
      </header>

      {/* Left Panel: Fleet Roster */}
      <aside className="panel panel-left">
        <div className="panel-header">
          <span>FLEET ROSTER ({drones.length})</span>
          <button
            className="btn btn-compact"
            title="Spawn a configurable autonomous Multirotor, VTOL, Fixed-Wing, Ground UGV, or Maritime USV"
            onClick={() => {
              applySpawnKindDefaults(spawnKind);
              setSpawnModalOpen(true);
            }}
          >
            <Plus size={11} /> Vehicle
          </button>
        </div>
        <div className="panel-scroll">
          {drones.map((d) => {
            const mode = d.flight_status?.mode ?? 0;
            const batt = d.power?.battery_pct ?? 0;
            const rtbMin = (d.power?.time_to_rtb_s ?? 0) / 60;
            const alt = d.pose?.global?.alt_rel_m ?? 0;
            const pMode = POWER_MODE_LABELS[d.power?.power_mode ?? 1] ?? 'NORMAL';
            const navSrc = d.pose?.nav_source ?? 2;
            const navLabel = NAV_SOURCE_LABELS[navSrc] ?? 'GPS';
            const kindNum = Number(d.capability?.kind ?? 1);
            const kindLabel = VEHICLE_KIND_LABELS[kindNum] ?? 'QUAD';
            const killed = killedDrones.includes(d.id);
            const revoked = revokedDrones.includes(d.id);
            const nodeConn = snapshot?.topology?.nodes?.[d.id];
            const bearer = nodeConn?.bearer ?? d.comms?.bearer ?? 1;
            const disconnected = killed || revoked || (nodeConn ? !nodeConn.can_reach_base : false);
            const selected = d.id === selectedDroneId;

            return (
              <div
                key={d.id}
                className={`card ${selected ? 'card-selected' : ''} ${killed || revoked ? 'card-killed' : ''}`}
                onClick={() => setSelectedDroneId(d.id)}
              >
                <div className="card-row">
                  <strong className="mono" style={{ display: 'inline-flex', alignItems: 'center', gap: 5 }}>
                    {d.id.toUpperCase()}
                    <span className={`kind-badge kind-${kindNum}`}>{kindLabel}</span>
                  </strong>
                  <div className="badge-row">
                    <span className={`nav-badge nav-${navSrc}`}>{navLabel}</span>
                    <span className={`bearer-badge bearer-${revoked || killed ? 5 : bearer}`}>
                      {revoked ? 'REVOKED' : killed ? 'FAULT' : BEARER_LABELS[bearer] ?? 'LINK'}
                    </span>
                    <span className={`mode-badge mode-${mode}`}>
                      {revoked
                        ? 'BLOCKED'
                        : killed
                        ? 'LOST'
                        : disconnected
                        ? 'BUFFER'
                        : FLIGHT_MODE_LABELS[mode] ?? 'IDLE'}
                    </span>
                  </div>
                </div>

                <div className="telemetry-grid">
                  <div>
                    <span className="label">ALT</span>
                    <span className="val">{alt.toFixed(0)}m</span>
                  </div>
                  <div>
                    <span className="label">BATT</span>
                    <span className="val">{batt.toFixed(0)}%</span>
                  </div>
                  <div>
                    <span className="label">TIME-TO-RTB</span>
                    <span className="val">{rtbMin.toFixed(1)}m</span>
                  </div>
                </div>

                <div className="battery-track">
                  <div
                    className="battery-fill"
                    style={{
                      width: `${Math.max(4, Math.min(100, batt))}%`,
                      background: killed ? '#ef4444' : batt > 35 ? '#22d3ee' : batt > 20 ? '#facc15' : '#ef4444',
                    }}
                  />
                </div>

                {d.task_status && d.task_status.task_id && (
                  <div className="task-status-row mono">
                    <span>
                      TASK: {TASK_STATE_LABELS[d.task_status.state] ?? 'ACTIVE'} ({Math.round(d.task_status.progress_pct)}%)
                    </span>
                    <span className="muted">
                      {d.task_catalog?.supported_kinds?.length
                        ? `${d.task_catalog.supported_kinds.length} plays`
                        : ''}
                    </span>
                  </div>
                )}

                <div className="card-footer">
                  <span className="power-tag">
                    <BatteryCharging size={12} /> {pMode}
                  </span>
                  <div className="btn-group">
                    <button
                      className="btn-icon"
                      title="Open Live EO/IR Sensor Feed + MISB 0601 KLV HUD"
                      onClick={(e) => {
                        e.stopPropagation();
                        setSensorFeedDroneId(d.id);
                      }}
                    >
                      <Video size={12} />
                    </button>
                    <button
                      className="btn-icon"
                      title="Hold Position"
                      onClick={(e) => {
                        e.stopPropagation();
                        sendDroneCommand(d.id, 'hold');
                      }}
                    >
                      <Pause size={12} />
                    </button>
                    <button
                      className="btn-icon"
                      title="Perch & Stare Sentinel (0W Propulsion)"
                      onClick={(e) => {
                        e.stopPropagation();
                        sendDroneCommand(d.id, 'perch');
                      }}
                    >
                      <Eye size={12} />
                    </button>
                    <button
                      className="btn-icon btn-icon-warn"
                      title="Return to Base"
                      onClick={(e) => {
                        e.stopPropagation();
                        sendDroneCommand(d.id, 'rtb');
                      }}
                    >
                      <Home size={12} />
                    </button>
                    <button
                      className={`btn-icon ${killed ? 'btn-icon-active-danger' : 'btn-icon-danger'}`}
                      title={killed ? 'Restore Drone' : 'Simulate Drone Failure (Triggers CBBA Self-Healing)'}
                      onClick={(e) => {
                        e.stopPropagation();
                        toggleKillDrone(d.id);
                      }}
                    >
                      <ZapOff size={12} />
                    </button>
                    <button
                      className={`btn-icon ${revoked ? 'btn-icon-active-danger' : 'btn-icon-danger'}`}
                      title={
                        revoked
                          ? 'Re-admit Drone Credentials'
                          : 'Revoke Compromised Drone (Blacklist Keys & Certs)'
                      }
                      onClick={(e) => {
                        e.stopPropagation();
                        toggleRevokeDrone(d.id);
                      }}
                    >
                      <ShieldOff size={12} />
                    </button>
                  </div>
                </div>
              </div>
            );
          })}
        </div>
      </aside>

      {/* Right Panel: Mission Tasking, DDIL Chaos & ISR Tracks */}
      <aside className="panel panel-right">
        <div className="panel-header">
          <span>MISSION & DDIL CHAOS</span>
          <span className="muted">PHASE 2</span>
        </div>

        <div className="mission-controls">
          <button
            className="btn btn-primary full-width"
            onClick={() => launchPolygonMission('search', DEMO_SECTOR_POLYGON)}
          >
            <Play size={14} /> QUICK LAUNCH: DEMO ISR SECTOR
          </button>

          <button
            className="btn btn-secondary full-width"
            onClick={() => setScenariosModalOpen(true)}
            title="Switch live simulation scenario profile (fleet, weather, NFZs, EW/DAA chaos)"
          >
            <Compass size={14} /> SCENARIOS ({(snapshot?.active_scenario ?? 'isr-baseline').toUpperCase()})
          </button>

          <div className="draw-row">
            <button
              className="btn btn-secondary"
              onClick={holdAll}
              title="Pause all reachable aircraft in mid-air hover"
            >
              <Pause size={13} /> Hold All
            </button>
            <button
              className="btn btn-danger"
              onClick={resetDemo}
              title="Stop mission, clear chaos & No-Fly Zones, and recall fleet to docks"
            >
              <RotateCcw size={13} /> Stop & Reset
            </button>
          </div>

          <div className="draw-row">
            <button
              className={`btn ${drawMode === 'search' ? 'btn-active' : 'btn-secondary'}`}
              onClick={() => {
                setDrawMode(drawMode === 'search' ? 'none' : 'search');
                setDraftPolygon([]);
              }}
            >
              <Pentagon size={13} /> Draw Search
            </button>
            <button
              className={`btn ${drawMode === 'patrol' ? 'btn-active' : 'btn-secondary'}`}
              onClick={() => {
                setDrawMode(drawMode === 'patrol' ? 'none' : 'patrol');
                setDraftPolygon([]);
              }}
            >
              <Pentagon size={13} /> Draw Patrol
            </button>
          </div>

          <div className="draw-row">
            <button
              className={`btn ${drawMode === 'nfz' ? 'btn-nfz-active' : 'btn-nfz'}`}
              onClick={() => {
                setDrawMode(drawMode === 'nfz' ? 'none' : 'nfz');
                setDraftPolygon([]);
              }}
            >
              <ShieldAlert size={13} /> Draw No-Fly Zone
            </button>
            <button
              className="btn btn-secondary"
              onClick={triggerAdsbIntruder}
              title="Spawn moving manned helicopter (MEDEVAC-1) to trigger automated FAA Part 108 DAA yielding"
            >
              <Plane size={13} /> Manned Heli (DAA)
            </button>
          </div>

          <div className="draw-row">
            <button className="btn btn-secondary" onClick={openCotPreview}>
              <FileCode2 size={13} /> CoT
            </button>
            <button
              className="btn btn-secondary"
              onClick={openKlvPreview}
              title="Inspect live binary MISB ST 0601.19 KLV telemetry packet (STANAG 4609)"
            >
              <FileCode2 size={13} /> KLV
            </button>
            <button
              className="btn btn-secondary"
              onClick={exportGeoJson}
              title="Export mission, Keep-Out NFZs, and tracks as GeoJSON (QGIS / ATAK / Google Earth)"
            >
              <Download size={12} /> GeoJSON
            </button>
            <button
              className="btn btn-secondary"
              style={{ flex: 'none', padding: '7px 8px' }}
              onClick={() => geojsonInputRef.current?.click()}
              title="Import site GeoJSON Keep-Out NFZs or Search polygon"
            >
              <Upload size={12} />
            </button>
            <input
              ref={geojsonInputRef}
              type="file"
              accept=".geojson,.json,application/geo+json"
              style={{ display: 'none' }}
              onChange={handleImportGeoJsonFile}
            />
          </div>

          <div className="draw-row">
            <button
              className={`btn ${replayActive ? 'btn-active' : 'btn-secondary'}`}
              onClick={toggleMissionReplay}
              title="Scrub and replay recorded MCAP mission timeline in the 3D map"
            >
              <History size={13} /> {replayActive ? 'Exit Replay' : 'Replay'}
            </button>
            <button
              className="btn btn-secondary"
              onClick={openAarReport}
              title="Generate one-click After-Action & FAA Part 108 Compliance Audit Report"
            >
              <FileText size={13} /> AAR Report
            </button>
            <button
              className="btn btn-secondary"
              onClick={() => setSensorFeedDroneId(selectedDroneId ?? drones[0]?.id ?? 'drone-1')}
              title="Open Live EO/IR Gimbal Feed with synchronized MISB ST 0601.19 KLV HUD"
            >
              <Video size={13} /> EO/IR
            </button>
          </div>

          <button className="btn btn-relay full-width" onClick={deployRelay}>
            <Radio size={13} /> Deploy 88m Airborne Comms Relay
          </button>

          <div className="draw-row">
            <button
              className="btn btn-secondary"
              onClick={toggleMultiDomain}
              title="Launch heterogeneous Multi-Domain team: Fixed-Wing FW-SCOUT-1 + Ground Rover UGV-1 + Quadrotors"
            >
              <Plane size={12} /> Multi-Domain
            </button>
            <button
              className="btn btn-secondary"
              onClick={triangulateJammer}
              title="Run 3-drone RF TDOA multilateration to pinpoint a hidden GPS jammer"
            >
              <Crosshair size={12} /> Jammer TDOA
            </button>
            <button
              className={`btn ${drones.length >= 20 ? 'btn-active' : 'btn-secondary'}`}
              onClick={toggleSwarmStress}
              title="Toggle 50-UAS live swarm scale stress mode"
            >
              <Activity size={12} /> {drones.length >= 20 ? '4-UAS' : '50-UAS'}
            </button>
          </div>

          {drawMode !== 'none' && (
            <div className={`draw-banner ${drawMode === 'nfz' ? 'draw-banner-nfz' : ''}`}>
              <span>
                {drawMode === 'nfz'
                  ? `Click map to place No-Fly Zone vertices (${draftPolygon.length} pts)`
                  : `Click map to place vertices (${draftPolygon.length} pts)`}
              </span>
              <div className="draw-row">
                <button
                  className={`btn ${drawMode === 'nfz' ? 'btn-danger' : 'btn-primary'}`}
                  disabled={draftPolygon.length < 3}
                  onClick={() => launchPolygonMission(drawMode, draftPolygon)}
                >
                  {drawMode === 'nfz' ? 'Publish No-Fly Zone' : `Launch ${drawMode.toUpperCase()}`}
                </button>
                <button
                  className="btn btn-secondary"
                  onClick={() => {
                    setDraftPolygon([]);
                    setDrawMode('none');
                  }}
                >
                  <Trash2 size={13} /> Cancel
                </button>
              </div>
            </div>
          )}
        </div>

        {(geoShapes.length > 0 || airTraffic.length > 0) && (
          <div className="airspace-strip">
            <div className="panel-header" style={{ marginTop: 10, marginBottom: 6 }}>
              <span>AIRSPACE &amp; EXTERNAL FEEDS</span>
              <span className="muted">
                {geoShapes.length} NFZ · {airTraffic.length} ADS-B
              </span>
            </div>
            <div className="airspace-list">
              {geoShapes.map((g) => (
                <div key={g.id} className="airspace-chip chip-nfz">
                  <span>
                    <ShieldAlert size={11} /> {g.geo_shape?.label ?? g.id}
                  </span>
                  <button
                    className="btn-icon btn-icon-danger"
                    title="Clear No-Fly Zone"
                    onClick={() => deleteNoFlyZone(g.id)}
                  >
                    <Trash2 size={11} />
                  </button>
                </div>
              ))}
              {airTraffic.map((a) => (
                <div key={a.id} className="airspace-chip chip-adsb mono">
                  <span>
                    <Plane size={11} /> {a.air_traffic?.callsign} ({Math.round(a.pose?.global?.alt_rel_m ?? 0)}m)
                  </span>
                  <span className="muted">{a.air_traffic?.source ?? 'ADS-B'}</span>
                </div>
              ))}
            </div>
          </div>
        )}

        <div className="panel-header" style={{ marginTop: 12 }}>
          <span>DETECTED ISR TRACKS ({tracks.length})</span>
          <span className="muted">FUSED</span>
        </div>

        <div className="panel-scroll" style={{ maxHeight: 220 }}>
          {tracks.length === 0 ? (
            <div className="empty-state">
              No targets detected yet. Launch a Search Sector to sweep with onboard sensors.
            </div>
          ) : (
            tracks.map((t) => {
              const thumbVer = snapshot?.thumbnails?.[t.id];
              const thumbUrl = thumbVer
                ? apiUrl(`/api/entities/${encodeURIComponent(t.id)}/thumbnail?v=${thumbVer}`)
                : null;
              return (
                <div key={t.id} className="card card-track">
                  <div className="track-card-body">
                    {thumbUrl && (
                      <button
                        type="button"
                        className="track-thumb-btn"
                        title="Expand compact RF edge-vision snapshot"
                        onClick={() =>
                          setPreviewThumb({
                            id: t.id,
                            label: `${t.track?.classification ?? 'Target'} (${Math.round((t.track?.confidence ?? 0) * 100)}%)`,
                            src: thumbUrl,
                          })
                        }
                      >
                        <img
                          className="track-thumb-img"
                          src={thumbUrl}
                          alt={t.track?.classification ?? t.id}
                        />
                      </button>
                    )}
                    <div className="track-card-info">
                      <div className="card-row">
                        <strong className="track-title">
                          <Crosshair size={13} /> {t.track?.classification}
                        </strong>
                        <span className="conf-badge">
                          {Math.round((t.track?.confidence ?? 0) * 100)}%
                        </span>
                      </div>
                      <div className="track-meta mono">
                        {t.id} · ±{(t.pose?.position_std_m ?? 1.8).toFixed(1)}m
                        {t.provenance?.contributing_ids?.length
                          ? ` · ${t.provenance.contributing_ids.join('+')}`
                          : ''}
                      </div>
                    </div>
                  </div>
                  <div className="card-footer">
                    <span className="muted">
                      {t.track?.assigned_drone_id
                        ? `TRACKED BY ${t.track.assigned_drone_id.toUpperCase()}`
                        : 'UNASSIGNED'}
                    </span>
                    <button
                      className={`btn ${t.track?.assigned_drone_id ? 'btn-tracking-active' : 'btn-track'}`}
                      onClick={() => assignTracker(t.id)}
                    >
                      <Crosshair size={12} />{' '}
                      {t.track?.assigned_drone_id ? 'Reassign' : 'Assign Tracker'}
                    </button>
                  </div>
                </div>
              );
            })
          )}
        </div>

        <div className="panel-header" style={{ marginTop: 10 }}>
          <span>AUTONOMY & MESH LOG</span>
          <span className="muted">LIVE</span>
        </div>
        <div className="event-log mono">
          {(snapshot?.events ?? []).slice(-6).reverse().map((ev, i) => (
            <div key={i} className="event-line">
              &gt; {ev}
            </div>
          ))}
        </div>
      </aside>

      {previewThumb && (
        <div className="modal-backdrop" onClick={() => setPreviewThumb(null)}>
          <div className="modal-card modal-thumb" onClick={(e) => e.stopPropagation()}>
            <div className="panel-header">
              <span>EDGE VISION SNAPSHOT · {previewThumb.label}</span>
              <button className="btn btn-compact" onClick={() => setPreviewThumb(null)}>
                Close
              </button>
            </div>
            <img className="thumb-modal-img" src={previewThumb.src} alt={previewThumb.label} />
            <div className="track-meta mono" style={{ marginTop: 8 }}>
              Entity: {previewThumb.id} · Compact RF JPEG crop via OpenFleet Vision Sidecar
            </div>
          </div>
        </div>
      )}

      {cotXml && (
        <div className="modal-backdrop" onClick={() => setCotXml(null)}>
          <div className="modal-card" onClick={(e) => e.stopPropagation()}>
            <div className="panel-header">
              <span>ATAK CURSOR-ON-TARGET (CoT) 2-WAY XML STREAM</span>
              <div style={{ display: 'flex', gap: 6 }}>
                <button className="btn btn-primary" style={{ padding: '4px 8px', fontSize: 10 }} onClick={injectSampleAtakMarker}>
                  Test 2-Way Ingest
                </button>
                <button className="btn btn-compact" onClick={() => setCotXml(null)}>
                  Close
                </button>
              </div>
            </div>
            <pre className="cot-pre mono">{cotXml}</pre>
          </div>
        </div>
      )}

      {klvJson && (
        <div className="modal-backdrop" onClick={() => setKlvJson(null)}>
          <div className="modal-card" onClick={(e) => e.stopPropagation()}>
            <div className="panel-header">
              <span>MISB ST 0601.19 UAS DATALINK KLV (STANAG 4609)</span>
              <button className="btn btn-compact" onClick={() => setKlvJson(null)}>
                Close
              </button>
            </div>
            <pre className="cot-pre mono">{klvJson}</pre>
          </div>
        </div>
      )}

      {sensorFeedDrone && (
        <SensorFeedModal
          apiBase={apiBase}
          drone={sensorFeedDrone}
          tracks={tracks}
          onClose={() => setSensorFeedDroneId(null)}
          onAssignTracker={assignTracker}
        />
      )}

      {desktopModalOpen && desktopStatus && (
        <DesktopProfileModal
          status={desktopStatus}
          onClose={() => setDesktopModalOpen(false)}
          onApplied={(next) => {
            setDesktopStatus(next);
            setApiBase(next.api_base);
            setTrails({});
            setSnapshot(null);
            notify(`Connected to ${next.api_base} (${next.profile.mode.toUpperCase()})`);
          }}
        />
      )}

      {scenariosModalOpen && (
        <ScenariosModal
          apiUrl={apiUrl}
          activeScenarioId={snapshot?.active_scenario ?? 'isr-baseline'}
          onClose={() => setScenariosModalOpen(false)}
          onActivated={(sc) => {
            setTrails({});
            setDrawMode('none');
            setDraftPolygon([]);
            setCopilotProposal(null);
            notify(`Scenario launched: ${sc.name} (${sc.vehicles.length} assets)`);
          }}
        />
      )}

      {spawnModalOpen && (
        <div className="modal-backdrop" onClick={() => setSpawnModalOpen(false)}>
          <div className="modal-card modal-spawn" onClick={(e) => e.stopPropagation()}>
            <div className="panel-header" style={{ marginBottom: 12 }}>
              <span>SPAWN CONFIGURABLE AUTONOMOUS VEHICLE</span>
              <button className="btn btn-compact" onClick={() => setSpawnModalOpen(false)}>
                Close
              </button>
            </div>
            <form onSubmit={submitSpawnVehicle} className="spawn-form">
              <div className="spawn-kind-grid">
                {(
                  [
                    ['multirotor', 'Multirotor (Quad)'],
                    ['vtol', 'VTOL Hybrid'],
                    ['fixed_wing', 'Fixed-Wing ISR'],
                    ['ground', 'Ground UGV'],
                    ['maritime', 'Maritime USV'],
                  ] as const
                ).map(([k, label]) => (
                  <button
                    key={k}
                    type="button"
                    className={`btn ${spawnKind === k ? 'btn-primary' : 'btn-secondary'}`}
                    onClick={() => applySpawnKindDefaults(k)}
                  >
                    {label}
                  </button>
                ))}
              </div>
              <div className="spawn-fields">
                <label>
                  <span>Vehicle ID</span>
                  <input
                    id="spawn-vehicle-id"
                    name="spawnVehicleId"
                    type="text"
                    className="sensor-url-input mono"
                    value={spawnId}
                    onChange={(e) => setSpawnId(e.target.value)}
                    required
                  />
                </label>
                <label>
                  <span>Cruise Speed (m/s)</span>
                  <input
                    id="spawn-vehicle-speed"
                    name="spawnVehicleSpeed"
                    type="number"
                    min={2}
                    max={45}
                    className="sensor-url-input mono"
                    value={spawnSpeed}
                    onChange={(e) => setSpawnSpeed(Number(e.target.value))}
                  />
                </label>
                <label>
                  <span>Default Alt AGL (m)</span>
                  <input
                    id="spawn-vehicle-alt"
                    name="spawnVehicleAlt"
                    type="number"
                    min={0}
                    max={150}
                    disabled={spawnKind === 'ground' || spawnKind === 'maritime'}
                    className="sensor-url-input mono"
                    value={spawnKind === 'ground' || spawnKind === 'maritime' ? 0 : spawnAlt}
                    onChange={(e) => setSpawnAlt(Number(e.target.value))}
                  />
                </label>
                <label>
                  <span>Initial Battery (%)</span>
                  <input
                    id="spawn-vehicle-batt"
                    name="spawnVehicleBatt"
                    type="number"
                    min={20}
                    max={100}
                    className="sensor-url-input mono"
                    value={spawnBattery}
                    onChange={(e) => setSpawnBattery(Number(e.target.value))}
                  />
                </label>
              </div>
              <div className="draw-row" style={{ marginTop: 12 }}>
                <button type="submit" className="btn btn-primary full-width">
                  <Plus size={13} /> Spawn Live Autonomous Agent
                </button>
              </div>
            </form>
          </div>
        </div>
      )}

      {/* Bottom-Center Offline C2 Mission Copilot + Replay Timeline Bar */}
      <div className="copilot-dock">
        {replayActive && replayData && (
          <div className="replay-bar">
            <div className="replay-top">
              <div style={{ display: 'flex', alignItems: 'center', gap: 6 }}>
                <span className="pill pill-purple">MCAP REPLAY</span>
                <span className="mono" style={{ fontSize: 11, color: '#cbd5e1' }}>
                  T+{replayIdx}s / {Math.max(0, replayData.frames.length - 1)}s
                </span>
              </div>
              <div style={{ display: 'flex', gap: 5 }}>
                <button
                  className="btn btn-compact"
                  onClick={() => setReplayPlaying((p) => !p)}
                >
                  {replayPlaying ? <Pause size={11} /> : <Play size={11} />}{' '}
                  {replayPlaying ? 'Pause' : 'Play'}
                </button>
                <button
                  className="btn btn-compact"
                  onClick={() =>
                    setReplaySpeed((s) => (s === 1 ? 4 : s === 4 ? 10 : 1))
                  }
                >
                  {replaySpeed}x
                </button>
                <button
                  className="btn btn-primary"
                  style={{ padding: '3px 8px', fontSize: 10 }}
                  onClick={toggleMissionReplay}
                >
                  LIVE
                </button>
              </div>
            </div>

            <input
              type="range"
              className="replay-slider"
              min={0}
              max={Math.max(0, replayData.frames.length - 1)}
              value={replayIdx}
              onChange={(e) => {
                setReplayPlaying(false);
                setReplayIdx(Number(e.target.value));
              }}
            />

            {replayData.milestones.length > 0 && (
              <div className="replay-milestones">
                {replayData.milestones.slice(-6).map((m, i) => (
                  <button
                    key={`${m.frame_idx}-${i}`}
                    className="milestone-chip mono"
                    title={m.label}
                    onClick={() => {
                      setReplayPlaying(false);
                      setReplayIdx(m.frame_idx);
                    }}
                  >
                    {m.kind} @{m.frame_idx}s
                  </button>
                ))}
              </div>
            )}
          </div>
        )}

        {copilotProposal && (
          <div className="copilot-proposal">
            <div className="card-row" style={{ marginBottom: 6 }}>
              <strong className="copilot-title">
                <Sparkles size={13} /> COPILOT MISSION DRAFT (HUMAN-ON-THE-LOOP)
              </strong>
              <div style={{ display: 'flex', gap: 5 }}>
                {copilotProposal.engine && (
                  <span className="pill pill-purple">
                    {copilotProposal.engine.toUpperCase()}
                  </span>
                )}
                <span className="pill pill-blue">{copilotProposal.actions.length} STEPS</span>
              </div>
            </div>
            <div className="copilot-summary">{copilotProposal.summary}</div>
            {copilotProposal.actions.length > 0 && (
              <ul className="copilot-steps">
                {copilotProposal.actions.map((a, idx) => (
                  <li key={idx}>{a.label}</li>
                ))}
              </ul>
            )}
            <div className="copilot-safety">{copilotProposal.safety_note}</div>
            <div className="draw-row" style={{ marginTop: 8 }}>
              {copilotProposal.actions.length > 0 && (
                <button className="btn btn-primary" onClick={approveCopilotProposal}>
                  <ShieldCheck size={13} /> Approve & Sign (Ed25519)
                </button>
              )}
              <button
                className="btn btn-secondary"
                onClick={() => {
                  setCopilotProposal(null);
                  setDraftPolygon([]);
                }}
              >
                {copilotProposal.actions.length > 0 ? 'Discard' : 'Close'}
              </button>
            </div>
          </div>
        )}

        <form
          className="copilot-bar"
          onSubmit={(e) => {
            e.preventDefault();
            draftCopilotMission();
          }}
        >
          <Sparkles size={15} className="copilot-icon" />
          <input
            id="copilot-prompt"
            name="copilotPrompt"
            className="copilot-input"
            type="text"
            placeholder='Mission Copilot: "Search east & deploy relay", "Spawn medevac heli", or "Fleet battery status?"'
            value={copilotInput}
            onChange={(e) => setCopilotInput(e.target.value)}
          />
          <button type="submit" className="btn btn-primary">
            Draft Plan
          </button>
        </form>
      </div>

      {toast && <div className="toast">{toast}</div>}
    </div>
  );
}
