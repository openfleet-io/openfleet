import { useEffect, useState } from 'react';
import { Compass, Play, Satellite, ShieldAlert, Thermometer, WifiOff, Wind } from 'lucide-react';

export interface ScenarioVehicleDto {
  id: string;
  kind: string;
}

export interface ScenarioProfileDto {
  id: string;
  name: string;
  category: string;
  description: string;
  wind_east_mps: number;
  wind_north_mps: number;
  ambient_temp_c: number;
  cellular_enabled: boolean;
  gps_jamming_enabled: boolean;
  spawn_adsb_intruder: boolean;
  vehicles: ScenarioVehicleDto[];
  keep_out_zones: { label: string }[];
}

interface ScenariosModalProps {
  apiUrl: (path: string) => string;
  activeScenarioId: string;
  onClose: () => void;
  onActivated: (scenario: ScenarioProfileDto) => void;
}

export default function ScenariosModal({
  apiUrl,
  activeScenarioId,
  onClose,
  onActivated,
}: ScenariosModalProps) {
  const [scenarios, setScenarios] = useState<ScenarioProfileDto[]>([]);
  const [loading, setLoading] = useState(true);
  const [launchingId, setLaunchingId] = useState<string | null>(null);
  const [error, setError] = useState<string | null>(null);

  useEffect(() => {
    let active = true;
    fetch(apiUrl('/api/scenarios'))
      .then((r) => (r.ok ? r.json() : Promise.reject(new Error('Failed to load scenarios'))))
      .then((data: { scenarios: ScenarioProfileDto[] }) => {
        if (active) {
          setScenarios(data.scenarios ?? []);
          setLoading(false);
        }
      })
      .catch((err) => {
        if (active) {
          setError(String(err));
          setLoading(false);
        }
      });
    return () => {
      active = false;
    };
  }, [apiUrl]);

  const activate = async (sc: ScenarioProfileDto) => {
    setLaunchingId(sc.id);
    setError(null);
    try {
      const res = await fetch(apiUrl(`/api/scenarios/${encodeURIComponent(sc.id)}`), {
        method: 'POST',
      });
      if (!res.ok) {
        setError(`Activation failed: ${await res.text()}`);
        setLaunchingId(null);
        return;
      }
      onActivated(sc);
      onClose();
    } catch (err) {
      setError(`Gateway unreachable: ${String(err)}`);
      setLaunchingId(null);
    }
  };

  return (
    <div className="modal-backdrop" onClick={onClose}>
      <div className="modal-card" style={{ maxWidth: 740 }} onClick={(e) => e.stopPropagation()}>
        <div className="panel-header">
          <span style={{ display: 'inline-flex', alignItems: 'center', gap: 6 }}>
            <Compass size={14} /> LIVE SIMULATION SCENARIO PROFILES (1-CLICK SWITCH)
          </span>
          <button className="btn btn-compact" onClick={onClose}>
            Close
          </button>
        </div>

        <div style={{ padding: 14, display: 'flex', flexDirection: 'column', gap: 10, maxHeight: '72vh', overflowY: 'auto' }}>
          {loading && <div className="empty-state">Loading scenario profiles...</div>}
          {error && <div style={{ color: '#f87171', fontSize: 11, fontFamily: 'monospace' }}>{error}</div>}

          {scenarios.map((sc) => {
            const windSpeed = Math.hypot(sc.wind_east_mps, sc.wind_north_mps).toFixed(1);
            const isActive = sc.id === activeScenarioId;
            return (
              <div
                key={sc.id}
                className={`card ${isActive ? 'card-selected' : ''}`}
                style={{ cursor: 'default', display: 'flex', flexDirection: 'column', gap: 8 }}
              >
                <div className="card-row">
                  <div style={{ display: 'flex', alignItems: 'center', gap: 8, flexWrap: 'wrap' }}>
                    <strong style={{ fontSize: 13 }}>{sc.name}</strong>
                    <span className="pill pill-blue">{sc.category}</span>
                    {isActive && <span className="pill pill-purple">ACTIVE</span>}
                  </div>
                  <button
                    type="button"
                    className="btn btn-primary"
                    style={{ padding: '5px 10px', fontSize: 11 }}
                    disabled={launchingId !== null}
                    onClick={() => activate(sc)}
                  >
                    <Play size={12} /> {launchingId === sc.id ? 'Launching...' : 'Launch Scenario'}
                  </button>
                </div>

                <div style={{ fontSize: 12, color: '#94a3b8', lineHeight: 1.45 }}>{sc.description}</div>

                <div style={{ display: 'flex', flexWrap: 'wrap', gap: 6, fontSize: 11, color: '#cbd5e1' }}>
                  <span className="power-tag mono">{sc.vehicles.length} VEHICLES</span>
                  <span className="power-tag mono">
                    <Wind size={11} /> {windSpeed} m/s
                  </span>
                  <span className="power-tag mono">
                    <Thermometer size={11} /> {sc.ambient_temp_c.toFixed(0)}°C
                  </span>
                  {!sc.cellular_enabled && (
                    <span className="power-tag mono" style={{ color: '#f43f5e' }}>
                      <WifiOff size={11} /> CELLULAR BLACKOUT
                    </span>
                  )}
                  {sc.gps_jamming_enabled && (
                    <span className="power-tag mono" style={{ color: '#fb923c' }}>
                      <Satellite size={11} /> GPS JAMMED (VIO/TRN)
                    </span>
                  )}
                  {sc.spawn_adsb_intruder && (
                    <span className="power-tag mono" style={{ color: '#facc15' }}>
                      <ShieldAlert size={11} /> MEDEVAC-1 DAA
                    </span>
                  )}
                  {sc.keep_out_zones.length > 0 && (
                    <span className="power-tag mono" style={{ color: '#f87171' }}>
                      {sc.keep_out_zones.length} KEEP-OUT NFZ
                    </span>
                  )}
                </div>
              </div>
            );
          })}
        </div>
      </div>
    </div>
  );
}
