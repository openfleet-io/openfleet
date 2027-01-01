export interface DesktopProfile {
  mode: 'simulated' | 'hardware_lan' | 'remote';
  fleet_preset: 'default' | 'mixed' | 'maritime';
  fleet_config_path: string;
  base_id: string;
  cipher: 'chacha20' | 'aes256gcm' | 'noop';
  keys_path: string;
  zenoh_router: boolean;
  zenoh_listen: string;
  zenoh_connect: string;
  origin_lat: number;
  origin_lon: number;
  origin_alt: number;
  pmtiles_path: string;
  remote_url: string;
}

export interface DesktopStatus {
  api_base: string;
  managed_gateway: boolean;
  gateway_pid: number | null;
  profile: DesktopProfile;
  platform: string;
}

interface TauriInternals {
  invoke: <T>(cmd: string, args?: Record<string, unknown>) => Promise<T>;
}

declare global {
  interface Window {
    __TAURI_INTERNALS__?: TauriInternals;
  }
}

export function isDesktopRuntime(): boolean {
  return typeof window !== 'undefined' && typeof window.__TAURI_INTERNALS__?.invoke === 'function';
}

export async function desktopInvoke<T>(
  cmd: string,
  args?: Record<string, unknown>
): Promise<T> {
  if (!isDesktopRuntime()) {
    throw new Error('Desktop runtime unavailable');
  }
  return window.__TAURI_INTERNALS__!.invoke<T>(cmd, args);
}
