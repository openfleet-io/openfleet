import { useEffect, useRef, useState } from 'react';
import { Crosshair, Eye, Radio, ShieldCheck, Video } from 'lucide-react';
import { Entity, FLIGHT_MODE_LABELS } from '../types';

interface KlvPacketDto {
  standard: string;
  drone_id: string;
  packet_len_bytes: number;
  packet_hex: string;
  checksum_hex: string;
  checksum_valid: boolean;
  timestamp_us: number;
  sensor_lat_deg: number;
  sensor_lon_deg: number;
  sensor_alt_amsl_m: number;
  platform_heading_deg: number;
}

interface SensorFeedModalProps {
  apiBase?: string;
  drone: Entity;
  tracks: Entity[];
  onClose: () => void;
  onAssignTracker: (trackId: string) => void;
}

export default function SensorFeedModal({
  apiBase = '',
  drone,
  tracks,
  onClose,
  onAssignTracker,
}: SensorFeedModalProps) {
  const [sensorMode, setSensorMode] = useState<'eo' | 'ir'>('ir');
  const [streamUrl, setStreamUrl] = useState('');
  const [useExternalStream, setUseExternalStream] = useState(false);
  const [klv, setKlv] = useState<KlvPacketDto | null>(null);
  const canvasRef = useRef<HTMLCanvasElement | null>(null);

  // Poll live MISB ST 0601.19 KLV telemetry from C2 Gateway at 2 Hz while open.
  useEffect(() => {
    let active = true;
    const poll = async () => {
      try {
        const res = await fetch(`${apiBase}/api/interop/klv/${encodeURIComponent(drone.id)}`);
        if (res.ok && active) {
          setKlv(await res.json());
        }
      } catch {
        // ignore transient poll error
      }
    };
    poll();
    const timer = window.setInterval(poll, 500);
    return () => {
      active = false;
      window.clearInterval(timer);
    };
  }, [apiBase, drone.id]);

  // Render live synthetic EO/IR aerial gimbal feed synchronized with drone pose & detected tracks.
  useEffect(() => {
    if (useExternalStream) return;
    const canvas = canvasRef.current;
    if (!canvas) return;
    const ctx = canvas.getContext('2d');
    if (!ctx) return;

    let animId = 0;
    const startTs = performance.now();

    const draw = (now: number) => {
      const t = (now - startTs) / 1000;
      const w = canvas.width;
      const h = canvas.height;
      const enu = drone.pose?.local_enu;
      const east = enu?.east_m ?? 0;
      const north = enu?.north_m ?? 0;
      const alt = Math.max(15, drone.pose?.global?.alt_rel_m ?? 45);
      const headingRad = ((drone.pose?.heading_deg ?? 0) * Math.PI) / 180;

      // Base EO daylight or IR WHOT thermal palette
      if (sensorMode === 'ir') {
        const grad = ctx.createRadialGradient(w / 2, h / 2, 30, w / 2, h / 2, w * 0.72);
        grad.addColorStop(0, '#1e293b');
        grad.addColorStop(1, '#090d16');
        ctx.fillStyle = grad;
      } else {
        const grad = ctx.createLinearGradient(0, 0, w, h);
        grad.addColorStop(0, '#1a2e22');
        grad.addColorStop(0.5, '#1f3329');
        grad.addColorStop(1, '#14221d');
        ctx.fillStyle = grad;
      }
      ctx.fillRect(0, 0, w, h);

      // Ground terrain grid drifting smoothly with aircraft ENU motion
      ctx.save();
      ctx.translate(w / 2, h / 2);
      ctx.rotate(-headingRad);
      const pxPerM = Math.max(2.2, 160 / alt);
      const gridStepM = 25;
      const offsetX = -((east % gridStepM) * pxPerM);
      const offsetY = (north % gridStepM) * pxPerM;

      ctx.strokeStyle =
        sensorMode === 'ir' ? 'rgba(148, 163, 184, 0.14)' : 'rgba(134, 239, 172, 0.14)';
      ctx.lineWidth = 1;
      for (let gx = -w; gx <= w; gx += gridStepM * pxPerM) {
        ctx.beginPath();
        ctx.moveTo(gx + offsetX, -h);
        ctx.lineTo(gx + offsetX, h);
        ctx.stroke();
      }
      for (let gy = -h; gy <= h; gy += gridStepM * pxPerM) {
        ctx.beginPath();
        ctx.moveTo(-w, gy + offsetY);
        ctx.lineTo(w, gy + offsetY);
        ctx.stroke();
      }

      // Simulated ground road/corridor feature for visual spatial reference
      ctx.strokeStyle =
        sensorMode === 'ir' ? 'rgba(203, 213, 225, 0.22)' : 'rgba(148, 163, 184, 0.28)';
      ctx.lineWidth = 6;
      ctx.beginPath();
      ctx.moveTo(-east * pxPerM - 400, north * pxPerM - 160 * pxPerM);
      ctx.lineTo(-east * pxPerM + 500, north * pxPerM - 180 * pxPerM);
      ctx.stroke();

      // Project live detected ISR tracks into gimbal camera coordinates
      for (const tr of tracks) {
        const tEnu = tr.pose?.local_enu;
        if (!tEnu) continue;
        const dx = (tEnu.east_m - east) * pxPerM;
        const dy = -(tEnu.north_m - north) * pxPerM;
        if (Math.abs(dx) > w * 0.46 || Math.abs(dy) > h * 0.44) continue;

        // Thermal hotspot blob in IR mode or vehicle silhouette in EO mode
        ctx.fillStyle = sensorMode === 'ir' ? 'rgba(248, 250, 252, 0.92)' : '#e2e8f0';
        ctx.beginPath();
        ctx.ellipse(dx, dy, 8, 5, 0, 0, Math.PI * 2);
        ctx.fill();

        // YOLO detection box + confidence badge (unrotated for crisp legibility)
        ctx.save();
        ctx.translate(dx, dy);
        ctx.rotate(headingRad);
        const locked = tr.track?.assigned_drone_id === drone.id;
        ctx.strokeStyle = locked ? '#22d3ee' : '#f97316';
        ctx.lineWidth = 2;
        ctx.strokeRect(-22, -16, 44, 32);

        ctx.fillStyle = locked ? 'rgba(8, 145, 178, 0.85)' : 'rgba(234, 88, 12, 0.85)';
        ctx.fillRect(-22, -31, 132, 15);
        ctx.fillStyle = '#ffffff';
        ctx.font = 'bold 10px ui-monospace, monospace';
        const conf = Math.round((tr.track?.confidence ?? 0) * 100);
        const label = `${(tr.track?.classification ?? 'TARGET').slice(0, 14)} ${conf}%`;
        ctx.fillText(label, -18, -20);
        ctx.restore();
      }
      ctx.restore();

      // Subtle scanline / thermal noise texture
      ctx.fillStyle = 'rgba(255, 255, 255, 0.025)';
      const scanY = (t * 60) % h;
      ctx.fillRect(0, scanY, w, 2);

      // Center gimbal crosshair reticle
      ctx.strokeStyle = sensorMode === 'ir' ? 'rgba(56, 189, 248, 0.85)' : 'rgba(74, 222, 128, 0.85)';
      ctx.lineWidth = 1.5;
      const cx = w / 2;
      const cy = h / 2;
      ctx.beginPath();
      ctx.moveTo(cx - 26, cy);
      ctx.lineTo(cx - 9, cy);
      ctx.moveTo(cx + 9, cy);
      ctx.lineTo(cx + 26, cy);
      ctx.moveTo(cx, cy - 22);
      ctx.lineTo(cx, cy - 8);
      ctx.moveTo(cx, cy + 8);
      ctx.lineTo(cx, cy + 22);
      ctx.stroke();

      // Corner framing brackets
      const m = 18;
      const b = 16;
      ctx.strokeStyle = 'rgba(226, 232, 240, 0.55)';
      ctx.beginPath();
      ctx.moveTo(m, m + b);
      ctx.lineTo(m, m);
      ctx.lineTo(m + b, m);
      ctx.moveTo(w - m - b, m);
      ctx.lineTo(w - m, m);
      ctx.lineTo(w - m, m + b);
      ctx.moveTo(m, h - m - b);
      ctx.lineTo(m, h - m);
      ctx.lineTo(m + b, h - m);
      ctx.moveTo(w - m - b, h - m);
      ctx.lineTo(w - m, h - m);
      ctx.lineTo(w - m, h - m - b);
      ctx.stroke();

      animId = window.requestAnimationFrame(draw);
    };

    animId = window.requestAnimationFrame(draw);
    return () => window.cancelAnimationFrame(animId);
  }, [drone, tracks, sensorMode, useExternalStream]);

  const modeLabel = FLIGHT_MODE_LABELS[drone.flight_status?.mode ?? 0] ?? 'IDLE';
  const batt = Math.round(drone.power?.battery_pct ?? 0);
  const altRel = (drone.pose?.global?.alt_rel_m ?? 0).toFixed(1);
  const heading = (drone.pose?.heading_deg ?? 0).toFixed(0).padStart(3, '0');

  return (
    <div className="modal-backdrop" onClick={onClose}>
      <div className="modal-card modal-sensor" onClick={(e) => e.stopPropagation()}>
        <div className="panel-header" style={{ marginBottom: 10 }}>
          <span style={{ display: 'inline-flex', alignItems: 'center', gap: 6 }}>
            <Video size={14} /> LIVE EO/IR SENSOR FEED · {drone.id.toUpperCase()} ({modeLabel})
          </span>
          <div style={{ display: 'flex', gap: 6 }}>
            <button
              className={`btn btn-compact ${sensorMode === 'ir' && !useExternalStream ? 'btn-primary' : ''}`}
              onClick={() => {
                setUseExternalStream(false);
                setSensorMode('ir');
              }}
            >
              IR WHOT
            </button>
            <button
              className={`btn btn-compact ${sensorMode === 'eo' && !useExternalStream ? 'btn-primary' : ''}`}
              onClick={() => {
                setUseExternalStream(false);
                setSensorMode('eo');
              }}
            >
              EO DAY
            </button>
            <button className="btn btn-compact" onClick={onClose}>
              Close
            </button>
          </div>
        </div>

        <div className="sensor-viewport">
          {useExternalStream && streamUrl ? (
            <img className="sensor-canvas" src={streamUrl} alt={`${drone.id} live stream`} />
          ) : (
            <canvas ref={canvasRef} width={640} height={360} className="sensor-canvas" />
          )}

          {/* Synchronized MISB ST 0601.19 KLV Tactical HUD Overlay */}
          <div className="hud-overlay hud-tl mono">
            <div>{useExternalStream ? 'EXT MJPEG/HLS' : sensorMode === 'ir' ? 'FLIR IR WHOT · 60° HFOV' : 'EO COLOR · 60° HFOV'}</div>
            <div>HDG {heading}° · AGL {altRel}m · BATT {batt}%</div>
          </div>

          <div className="hud-overlay hud-tr mono">
            <div style={{ display: 'inline-flex', alignItems: 'center', gap: 4 }}>
              <ShieldCheck size={11} className="text-green" />
              {klv ? `MISB 0601.19 · ${klv.checksum_hex} ${klv.checksum_valid ? 'OK' : 'ERR'}` : 'SYNCING KLV...'}
            </div>
            <div>{klv ? `${klv.packet_len_bytes}B STANAG 4609` : 'WAITING TELEMETRY'}</div>
          </div>

          <div className="hud-overlay hud-bl mono">
            <div>
              SNSR {klv ? `${klv.sensor_lat_deg.toFixed(5)}°, ${klv.sensor_lon_deg.toFixed(5)}°` : '---'}
            </div>
            <div>AMSL {klv ? `${klv.sensor_alt_amsl_m.toFixed(1)}m` : '---'}</div>
          </div>

          <div className="hud-overlay hud-br mono">
            <div>
              <Radio size={10} /> {drone.id.toUpperCase()} · {tracks.length} TRACK(S) IN SECTOR
            </div>
            <div style={{ opacity: 0.75 }}>
              KLV: {klv ? `${klv.packet_hex.slice(0, 26)}...` : '---'}
            </div>
          </div>
        </div>

        <div className="sensor-footer">
          <div className="sensor-stream-row">
            <input
              id="sensor-stream-url"
              name="sensorStreamUrl"
              type="text"
              className="sensor-url-input mono"
              placeholder="Optional Phase 3 live MJPEG/HTTP camera URL (e.g. http://jetson-1:8081/stream.mjpg)"
              value={streamUrl}
              onChange={(e) => setStreamUrl(e.target.value)}
            />
            <button
              className="btn btn-secondary"
              style={{ flex: 'none' }}
              disabled={!streamUrl.trim()}
              onClick={() => setUseExternalStream(true)}
            >
              <Eye size={12} /> Attach Stream
            </button>
          </div>

          {tracks.length > 0 && (
            <div className="sensor-track-actions">
              {tracks.slice(0, 3).map((tr) => (
                <button
                  key={tr.id}
                  className="btn btn-track"
                  onClick={() => onAssignTracker(tr.id)}
                >
                  <Crosshair size={12} /> Lock {tr.track?.classification ?? tr.id}
                </button>
              ))}
            </div>
          )}
        </div>
      </div>
    </div>
  );
}
