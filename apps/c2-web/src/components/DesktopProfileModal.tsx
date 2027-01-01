import { useState } from 'react';
import { FolderOpen, Globe, Monitor, Radio, RefreshCw, ShieldCheck } from 'lucide-react';
import { DesktopProfile, DesktopStatus, desktopInvoke } from '../desktop';

interface DesktopProfileModalProps {
  status: DesktopStatus;
  onClose: () => void;
  onApplied: (next: DesktopStatus) => void;
}

export default function DesktopProfileModal({
  status,
  onClose,
  onApplied,
}: DesktopProfileModalProps) {
  const [profile, setProfile] = useState<DesktopProfile>({ ...status.profile });
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState<string | null>(null);

  const pickFile = async (
    title: string,
    extensions: string[],
    field: 'keys_path' | 'fleet_config_path' | 'pmtiles_path'
  ) => {
    try {
      const selected = await desktopInvoke<string | null>('desktop_pick_file', {
        title,
        extensions,
      });
      if (selected) {
        setProfile((prev) => ({ ...prev, [field]: selected }));
      }
    } catch (err) {
      setError(`File picker failed: ${String(err)}`);
    }
  };

  const applyProfile = async () => {
    setBusy(true);
    setError(null);
    try {
      const updated = await desktopInvoke<DesktopStatus>('desktop_apply_profile', { profile });
      onApplied(updated);
      onClose();
    } catch (err) {
      setError(String(err));
    } finally {
      setBusy(false);
    }
  };

  return (
    <div className="modal-backdrop" onClick={onClose}>
      <div className="modal-card" style={{ maxWidth: 620 }} onClick={(e) => e.stopPropagation()}>
        <div className="panel-header">
          <span style={{ display: 'inline-flex', alignItems: 'center', gap: 6 }}>
            <Monitor size={14} /> OPENFLEET COMMAND CENTER · DESKTOP CONNECTION
          </span>
          <button className="btn btn-compact" onClick={onClose}>
            Close
          </button>
        </div>

        <div style={{ padding: 14, display: 'flex', flexDirection: 'column', gap: 12 }}>
          <div style={{ fontSize: 11, color: '#94a3b8' }}>
            Runtime: <span className="mono">{status.platform}</span> · Active Gateway:{' '}
            <span className="mono">{status.api_base}</span>
            {status.gateway_pid ? ` (PID ${status.gateway_pid})` : ''}
          </div>

          <div style={{ display: 'grid', gridTemplateColumns: '1fr 1fr 1fr', gap: 6 }}>
            <button
              type="button"
              className={`btn btn-compact ${profile.mode === 'simulated' ? 'btn-primary' : 'btn-secondary'}`}
              onClick={() => setProfile((p) => ({ ...p, mode: 'simulated' }))}
            >
              <Monitor size={12} /> Simulated Fleet
            </button>
            <button
              type="button"
              className={`btn btn-compact ${profile.mode === 'hardware_lan' ? 'btn-primary' : 'btn-secondary'}`}
              onClick={() => setProfile((p) => ({ ...p, mode: 'hardware_lan', zenoh_router: true }))}
            >
              <Radio size={12} /> Live Hardware LAN
            </button>
            <button
              type="button"
              className={`btn btn-compact ${profile.mode === 'remote' ? 'btn-primary' : 'btn-secondary'}`}
              onClick={() => setProfile((p) => ({ ...p, mode: 'remote' }))}
            >
              <Globe size={12} /> Remote C2 URL
            </button>
          </div>

          {profile.mode === 'remote' ? (
            <label style={{ display: 'flex', flexDirection: 'column', gap: 4, fontSize: 11 }}>
              Remote C2 Gateway URL
              <input
                id="desktop-remote-url"
                name="remote_url"
                className="copilot-input"
                placeholder="http://192.168.1.10:8080 or https://openfleet.hlforge.com"
                value={profile.remote_url}
                onChange={(e) => setProfile((p) => ({ ...p, remote_url: e.target.value }))}
              />
            </label>
          ) : (
            <>
              <div style={{ display: 'grid', gridTemplateColumns: '1fr 1fr', gap: 10 }}>
                <label style={{ display: 'flex', flexDirection: 'column', gap: 4, fontSize: 11 }}>
                  Base Station Identity
                  <select
                    id="desktop-base-id"
                    name="base_id"
                    className="copilot-input"
                    value={profile.base_id}
                    onChange={(e) => setProfile((p) => ({ ...p, base_id: e.target.value }))}
                  >
                    <option value="base-alpha">base-alpha</option>
                    <option value="base-bravo">base-bravo</option>
                  </select>
                </label>

                <label style={{ display: 'flex', flexDirection: 'column', gap: 4, fontSize: 11 }}>
                  Payload AEAD Cipher
                  <select
                    id="desktop-cipher"
                    name="cipher"
                    className="copilot-input"
                    value={profile.cipher}
                    onChange={(e) =>
                      setProfile((p) => ({
                        ...p,
                        cipher: e.target.value as DesktopProfile['cipher'],
                      }))
                    }
                  >
                    <option value="chacha20">ChaCha20-Poly1305 (Default)</option>
                    <option value="aes256gcm">AES-256-GCM (FIPS / Hardware AES)</option>
                    <option value="noop">No-Op (Type-1 / MANET Radio Crypto)</option>
                  </select>
                </label>
              </div>

              {profile.mode === 'simulated' && (
                <div style={{ display: 'grid', gridTemplateColumns: '1fr 1.4fr', gap: 10 }}>
                  <label style={{ display: 'flex', flexDirection: 'column', gap: 4, fontSize: 11 }}>
                    Fleet Preset
                    <select
                      id="desktop-fleet-preset"
                      name="fleet_preset"
                      className="copilot-input"
                      value={profile.fleet_preset}
                      onChange={(e) =>
                        setProfile((p) => ({
                          ...p,
                          fleet_preset: e.target.value as DesktopProfile['fleet_preset'],
                        }))
                      }
                    >
                      <option value="default">Default (4 Quads)</option>
                      <option value="mixed">Mixed Multi-Domain (6 Assets)</option>
                      <option value="maritime">Maritime Coastal (4 Assets)</option>
                    </select>
                  </label>

                  <label style={{ display: 'flex', flexDirection: 'column', gap: 4, fontSize: 11 }}>
                    Custom Fleet JSON (Optional)
                    <div style={{ display: 'flex', gap: 6 }}>
                      <input
                        id="desktop-fleet-config"
                        name="fleet_config_path"
                        className="copilot-input"
                        placeholder="Overrides preset..."
                        value={profile.fleet_config_path}
                        onChange={(e) =>
                          setProfile((p) => ({ ...p, fleet_config_path: e.target.value }))
                        }
                      />
                      <button
                        type="button"
                        className="btn btn-compact btn-secondary"
                        onClick={() =>
                          pickFile('Select OpenFleet FleetSpec JSON', ['json'], 'fleet_config_path')
                        }
                      >
                        <FolderOpen size={12} />
                      </button>
                    </div>
                  </label>
                </div>
              )}

              {profile.mode === 'hardware_lan' && (
                <div style={{ display: 'flex', flexDirection: 'column', gap: 8 }}>
                  <div style={{ display: 'grid', gridTemplateColumns: '1fr 1fr', gap: 10 }}>
                    <label style={{ display: 'flex', flexDirection: 'column', gap: 4, fontSize: 11 }}>
                      Zenoh Listen Endpoint
                      <input
                        id="desktop-zenoh-listen"
                        name="zenoh_listen"
                        className="copilot-input"
                        placeholder="tcp/0.0.0.0:7447"
                        value={profile.zenoh_listen}
                        onChange={(e) =>
                          setProfile((p) => ({ ...p, zenoh_listen: e.target.value }))
                        }
                      />
                    </label>
                    <label style={{ display: 'flex', flexDirection: 'column', gap: 4, fontSize: 11 }}>
                      Zenoh Connect Peers (comma-separated)
                      <input
                        id="desktop-zenoh-connect"
                        name="zenoh_connect"
                        className="copilot-input"
                        placeholder="tcp/192.168.1.10:7447"
                        value={profile.zenoh_connect}
                        onChange={(e) =>
                          setProfile((p) => ({ ...p, zenoh_connect: e.target.value }))
                        }
                      />
                    </label>
                  </div>
                  <label style={{ display: 'inline-flex', alignItems: 'center', gap: 6, fontSize: 11 }}>
                    <input
                      id="desktop-zenoh-router"
                      name="zenoh_router"
                      type="checkbox"
                      checked={profile.zenoh_router}
                      onChange={(e) =>
                        setProfile((p) => ({ ...p, zenoh_router: e.target.checked }))
                      }
                    />
                    Run Zenoh in Router mode (relay telemetry across LAN/MANET peers)
                  </label>
                </div>
              )}

              <label style={{ display: 'flex', flexDirection: 'column', gap: 4, fontSize: 11 }}>
                <span style={{ display: 'inline-flex', alignItems: 'center', gap: 4 }}>
                  <ShieldCheck size={12} /> Offline MissionKeyBundle JSON (Optional)
                </span>
                <div style={{ display: 'flex', gap: 6 }}>
                  <input
                    id="desktop-keys-path"
                    name="keys_path"
                    className="copilot-input"
                    placeholder="Leave empty for ephemeral mission keys"
                    value={profile.keys_path}
                    onChange={(e) => setProfile((p) => ({ ...p, keys_path: e.target.value }))}
                  />
                  <button
                    type="button"
                    className="btn btn-compact btn-secondary"
                    onClick={() => pickFile('Select MissionKeyBundle JSON', ['json'], 'keys_path')}
                  >
                    <FolderOpen size={12} />
                  </button>
                </div>
              </label>

              <label style={{ display: 'flex', flexDirection: 'column', gap: 4, fontSize: 11 }}>
                Air-Gapped Offline Map Pack (.pmtiles, Optional)
                <div style={{ display: 'flex', gap: 6 }}>
                  <input
                    id="desktop-pmtiles-path"
                    name="pmtiles_path"
                    className="copilot-input"
                    placeholder="Path to local .pmtiles archive for zero-internet maps"
                    value={profile.pmtiles_path}
                    onChange={(e) => setProfile((p) => ({ ...p, pmtiles_path: e.target.value }))}
                  />
                  <button
                    type="button"
                    className="btn btn-compact btn-secondary"
                    onClick={() =>
                      pickFile('Select Offline PMTiles Map Archive', ['pmtiles'], 'pmtiles_path')
                    }
                  >
                    <FolderOpen size={12} />
                  </button>
                </div>
              </label>

              <div style={{ display: 'grid', gridTemplateColumns: '1fr 1fr 1fr', gap: 8 }}>
                <label style={{ display: 'flex', flexDirection: 'column', gap: 4, fontSize: 11 }}>
                  GeoOrigin Lat (deg)
                  <input
                    id="desktop-origin-lat"
                    name="origin_lat"
                    type="number"
                    step="0.0001"
                    className="copilot-input"
                    value={profile.origin_lat}
                    onChange={(e) =>
                      setProfile((p) => ({ ...p, origin_lat: Number(e.target.value) || 0 }))
                    }
                  />
                </label>
                <label style={{ display: 'flex', flexDirection: 'column', gap: 4, fontSize: 11 }}>
                  GeoOrigin Lon (deg)
                  <input
                    id="desktop-origin-lon"
                    name="origin_lon"
                    type="number"
                    step="0.0001"
                    className="copilot-input"
                    value={profile.origin_lon}
                    onChange={(e) =>
                      setProfile((p) => ({ ...p, origin_lon: Number(e.target.value) || 0 }))
                    }
                  />
                </label>
                <label style={{ display: 'flex', flexDirection: 'column', gap: 4, fontSize: 11 }}>
                  GeoOrigin Alt (m)
                  <input
                    id="desktop-origin-alt"
                    name="origin_alt"
                    type="number"
                    step="1"
                    className="copilot-input"
                    value={profile.origin_alt}
                    onChange={(e) =>
                      setProfile((p) => ({ ...p, origin_alt: Number(e.target.value) || 0 }))
                    }
                  />
                </label>
              </div>
            </>
          )}

          {error && (
            <div style={{ color: '#f87171', fontSize: 11, fontFamily: 'monospace' }}>{error}</div>
          )}

          <div style={{ display: 'flex', justifyContent: 'flex-end', gap: 8, marginTop: 4 }}>
            <button type="button" className="btn btn-secondary" onClick={onClose} disabled={busy}>
              Cancel
            </button>
            <button type="button" className="btn btn-primary" onClick={applyProfile} disabled={busy}>
              <RefreshCw size={13} />{' '}
              {busy
                ? 'Starting Gateway...'
                : profile.mode === 'remote'
                ? 'Connect to Remote C2'
                : 'Apply & Restart Gateway'}
            </button>
          </div>
        </div>
      </div>
    </div>
  );
}
