#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

use std::io::{Read, Write};
use std::net::{TcpListener, TcpStream};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::Mutex;
use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};
use tauri::{Manager, RunEvent, State};

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
struct DesktopProfile {
    mode: String, // "simulated" | "hardware_lan" | "remote"
    fleet_preset: String,
    fleet_config_path: String,
    base_id: String,
    cipher: String,
    keys_path: String,
    zenoh_router: bool,
    zenoh_listen: String,
    zenoh_connect: String,
    origin_lat: f64,
    origin_lon: f64,
    origin_alt: f64,
    pmtiles_path: String,
    remote_url: String,
}

impl Default for DesktopProfile {
    fn default() -> Self {
        Self {
            mode: "simulated".into(),
            fleet_preset: "default".into(),
            fleet_config_path: String::new(),
            base_id: "base-alpha".into(),
            cipher: "chacha20".into(),
            keys_path: String::new(),
            zenoh_router: false,
            zenoh_listen: "tcp/0.0.0.0:7447".into(),
            zenoh_connect: String::new(),
            origin_lat: 37.4275,
            origin_lon: -122.1697,
            origin_alt: 30.0,
            pmtiles_path: String::new(),
            remote_url: "https://openfleet.hlforge.com".into(),
        }
    }
}

#[derive(Debug, Clone, Serialize)]
struct DesktopStatus {
    api_base: String,
    managed_gateway: bool,
    gateway_pid: Option<u32>,
    profile: DesktopProfile,
    platform: String,
}

struct ManagedGateway {
    child: Option<Child>,
    api_base: String,
    profile: DesktopProfile,
    config_dir: PathBuf,
}

impl ManagedGateway {
    fn stop(&mut self) {
        if let Some(mut child) = self.child.take() {
            let _ = child.kill();
            let _ = child.wait();
        }
    }

    fn status(&self) -> DesktopStatus {
        DesktopStatus {
            api_base: self.api_base.clone(),
            managed_gateway: self.child.is_some(),
            gateway_pid: self.child.as_ref().map(Child::id),
            profile: self.profile.clone(),
            platform: format!("{}/{}", std::env::consts::OS, std::env::consts::ARCH),
        }
    }

    fn save_profile(&self) {
        let _ = std::fs::create_dir_all(&self.config_dir);
        let path = self.config_dir.join("profile.json");
        if let Ok(json) = serde_json::to_string_pretty(&self.profile) {
            let _ = std::fs::write(path, json);
        }
    }
}

impl Drop for ManagedGateway {
    fn drop(&mut self) {
        self.stop();
    }
}

struct DesktopState(Mutex<ManagedGateway>);

fn load_saved_profile(config_dir: &Path) -> DesktopProfile {
    let path = config_dir.join("profile.json");
    std::fs::read_to_string(path)
        .ok()
        .and_then(|s| serde_json::from_str::<DesktopProfile>(&s).ok())
        .unwrap_or_default()
}

fn allocate_free_port() -> Result<u16, String> {
    let listener = TcpListener::bind("127.0.0.1:0")
        .map_err(|e| format!("Failed to allocate local port: {e}"))?;
    let port = listener
        .local_addr()
        .map_err(|e| format!("Failed to inspect local port: {e}"))?
        .port();
    Ok(port)
}

fn build_gateway_args(profile: &DesktopProfile, bind_addr: &str) -> Vec<String> {
    let mut args = vec![
        "--bind".to_string(),
        bind_addr.to_string(),
        "--base-id".to_string(),
        if profile.base_id.trim().is_empty() {
            "base-alpha".to_string()
        } else {
            profile.base_id.trim().to_string()
        },
        "--cipher".to_string(),
        if profile.cipher.trim().is_empty() {
            "chacha20".to_string()
        } else {
            profile.cipher.trim().to_string()
        },
        format!("--origin-lat={}", profile.origin_lat),
        format!("--origin-lon={}", profile.origin_lon),
        format!("--origin-alt={}", profile.origin_alt),
    ];

    if profile.mode == "hardware_lan" {
        args.push("--with-sim".into());
        args.push("false".into());
        if profile.zenoh_router {
            args.push("--zenoh-router".into());
        }
        for ep in profile
            .zenoh_listen
            .split(',')
            .map(str::trim)
            .filter(|s| !s.is_empty())
        {
            args.push("--zenoh-listen".into());
            args.push(ep.to_string());
        }
        for ep in profile
            .zenoh_connect
            .split(',')
            .map(str::trim)
            .filter(|s| !s.is_empty())
        {
            args.push("--zenoh-connect".into());
            args.push(ep.to_string());
        }
    } else {
        args.push("--with-sim".into());
        args.push("true".into());
        if !profile.fleet_config_path.trim().is_empty() {
            args.push("--fleet-config".into());
            args.push(profile.fleet_config_path.trim().to_string());
        } else {
            args.push("--fleet-preset".into());
            args.push(if profile.fleet_preset.trim().is_empty() {
                "default".into()
            } else {
                profile.fleet_preset.trim().to_string()
            });
        }
    }

    if !profile.keys_path.trim().is_empty() {
        args.push("--keys".into());
        args.push(profile.keys_path.trim().to_string());
    }
    if !profile.pmtiles_path.trim().is_empty() {
        args.push("--pmtiles".into());
        args.push(profile.pmtiles_path.trim().to_string());
    }
    args
}

fn resolve_gateway_binary() -> Result<PathBuf, String> {
    let exe_suffix = if cfg!(windows) { ".exe" } else { "" };
    let plain_name = format!("fleet-c2-gateway{exe_suffix}");

    if let Ok(curr_exe) = std::env::current_exe() {
        if let Some(dir) = curr_exe.parent() {
            let direct = dir.join(&plain_name);
            if direct.is_file() {
                return Ok(direct);
            }
            // Check Tauri sidecar naming (e.g. fleet-c2-gateway-x86_64-pc-windows-msvc.exe)
            if let Ok(entries) = std::fs::read_dir(dir) {
                for entry in entries.flatten() {
                    let p = entry.path();
                    if p.is_file() {
                        if let Some(name) = p.file_name().and_then(|n| n.to_str()) {
                            if name.starts_with("fleet-c2-gateway") && name.ends_with(exe_suffix) {
                                return Ok(p);
                            }
                        }
                    }
                }
            }
            // Dev fallback: walk up to workspace root target/{release,debug}
            for ancestor in dir.ancestors().take(6) {
                for profile_dir in ["release", "debug"] {
                    let cand = ancestor.join("target").join(profile_dir).join(&plain_name);
                    if cand.is_file() {
                        return Ok(cand);
                    }
                }
                let sidecar_dir = ancestor.join("binaries");
                if let Ok(entries) = std::fs::read_dir(sidecar_dir) {
                    for entry in entries.flatten() {
                        let p = entry.path();
                        if p.is_file() {
                            if let Some(name) = p.file_name().and_then(|n| n.to_str()) {
                                if name.starts_with("fleet-c2-gateway")
                                    && name.ends_with(exe_suffix)
                                {
                                    return Ok(p);
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    Ok(PathBuf::from(plain_name))
}

fn wait_for_gateway_health(port: u16, timeout: Duration) -> bool {
    let deadline = Instant::now() + timeout;
    let addr = format!("127.0.0.1:{port}");
    while Instant::now() < deadline {
        if let Ok(mut stream) = TcpStream::connect_timeout(
            &addr.parse().expect("valid loopback addr"),
            Duration::from_millis(250),
        ) {
            let _ = stream.set_read_timeout(Some(Duration::from_millis(400)));
            let req = format!(
                "GET /api/health HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\nConnection: close\r\n\r\n"
            );
            if stream.write_all(req.as_bytes()).is_ok() {
                let mut buf = [0u8; 128];
                if let Ok(n) = stream.read(&mut buf) {
                    if String::from_utf8_lossy(&buf[..n]).contains("200 OK") {
                        return true;
                    }
                }
            }
        }
        std::thread::sleep(Duration::from_millis(150));
    }
    false
}

fn start_profile_locked(
    mg: &mut ManagedGateway,
    profile: DesktopProfile,
) -> Result<DesktopStatus, String> {
    mg.stop();

    if profile.mode == "remote" {
        let trimmed = profile.remote_url.trim().trim_end_matches('/').to_string();
        if !trimmed.starts_with("http://") && !trimmed.starts_with("https://") {
            return Err("Remote C2 URL must start with http:// or https://".into());
        }
        mg.api_base = trimmed;
        mg.profile = profile;
        mg.save_profile();
        return Ok(mg.status());
    }

    let bin = resolve_gateway_binary()?;
    let port = allocate_free_port()?;
    let bind_addr = format!("127.0.0.1:{port}");
    let args = build_gateway_args(&profile, &bind_addr);

    let data_dir = mg.config_dir.join("runtime");
    let _ = std::fs::create_dir_all(data_dir.join("logs"));

    let mut cmd = Command::new(&bin);
    cmd.args(&args)
        .current_dir(&data_dir)
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null());

    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        const CREATE_NO_WINDOW: u32 = 0x0800_0000;
        cmd.creation_flags(CREATE_NO_WINDOW);
    }

    let child = cmd
        .spawn()
        .map_err(|e| format!("Failed to launch fleet-c2-gateway ({}): {e}", bin.display()))?;

    mg.child = Some(child);
    mg.api_base = format!("http://127.0.0.1:{port}");
    mg.profile = profile;
    mg.save_profile();

    if !wait_for_gateway_health(port, Duration::from_secs(10)) {
        mg.stop();
        return Err("Local fleet-c2-gateway did not pass /api/health within 10s".into());
    }

    Ok(mg.status())
}

#[tauri::command]
fn desktop_get_status(state: State<'_, DesktopState>) -> Result<DesktopStatus, String> {
    let mg = state.0.lock().map_err(|_| "Desktop state lock poisoned")?;
    Ok(mg.status())
}

#[tauri::command]
fn desktop_apply_profile(
    profile: DesktopProfile,
    state: State<'_, DesktopState>,
) -> Result<DesktopStatus, String> {
    let mut mg = state.0.lock().map_err(|_| "Desktop state lock poisoned")?;
    start_profile_locked(&mut mg, profile)
}

#[tauri::command]
fn desktop_pick_file(title: String, extensions: Vec<String>) -> Result<Option<String>, String> {
    let mut dialog = rfd::FileDialog::new().set_title(&title);
    if !extensions.is_empty() {
        let ext_refs: Vec<&str> = extensions.iter().map(String::as_str).collect();
        dialog = dialog.add_filter("Selected Format", &ext_refs);
    }
    Ok(dialog.pick_file().map(|p| p.to_string_lossy().into_owned()))
}

fn main() {
    // Avoid WebKitGTK DMABUF/WebGL2 black-screen issues on some Linux NVIDIA/Wayland drivers.
    #[cfg(target_os = "linux")]
    if std::env::var_os("WEBKIT_DISABLE_DMABUF_RENDERER").is_none()
        && std::env::var_os("OPENFLEET_WEBKIT_DMABUF").is_none()
    {
        std::env::set_var("WEBKIT_DISABLE_DMABUF_RENDERER", "1");
    }

    let app = tauri::Builder::default()
        .setup(|app| {
            let config_dir = app
                .path()
                .app_config_dir()
                .unwrap_or_else(|_| std::env::temp_dir().join("openfleet-c2"));
            let saved = load_saved_profile(&config_dir);
            let mut mg = ManagedGateway {
                child: None,
                api_base: "http://127.0.0.1:8080".into(),
                profile: saved.clone(),
                config_dir,
            };
            if let Err(err) = start_profile_locked(&mut mg, saved) {
                eprintln!("[openfleet-c2-desktop] initial gateway startup warning: {err}");
            }
            app.manage(DesktopState(Mutex::new(mg)));
            Ok(())
        })
        .invoke_handler(tauri::generate_handler![
            desktop_get_status,
            desktop_apply_profile,
            desktop_pick_file
        ])
        .build(tauri::generate_context!())
        .expect("error building OpenFleet Command Center");

    app.run(|app_handle, event| {
        if let RunEvent::Exit = event {
            if let Some(state) = app_handle.try_state::<DesktopState>() {
                if let Ok(mut mg) = state.0.lock() {
                    mg.stop();
                }
            }
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn simulated_profile_builds_preset_and_pmtiles_args() {
        let profile = DesktopProfile {
            mode: "simulated".into(),
            fleet_preset: "mixed".into(),
            pmtiles_path: "/maps/bay_area.pmtiles".into(),
            keys_path: "/keys/mission.json".into(),
            ..Default::default()
        };
        let args = build_gateway_args(&profile, "127.0.0.1:18080");
        assert!(args.windows(2).any(|w| w == ["--bind", "127.0.0.1:18080"]));
        assert!(args.windows(2).any(|w| w == ["--with-sim", "true"]));
        assert!(args.windows(2).any(|w| w == ["--fleet-preset", "mixed"]));
        assert!(args.iter().any(|a| a == "--origin-lon=-122.1697"));
        assert!(args
            .windows(2)
            .any(|w| w == ["--pmtiles", "/maps/bay_area.pmtiles"]));
        assert!(args
            .windows(2)
            .any(|w| w == ["--keys", "/keys/mission.json"]));
    }

    #[test]
    fn hardware_lan_profile_builds_zenoh_router_and_peers() {
        let profile = DesktopProfile {
            mode: "hardware_lan".into(),
            cipher: "aes256gcm".into(),
            zenoh_router: true,
            zenoh_listen: "tcp/0.0.0.0:7447".into(),
            zenoh_connect: "tcp/192.168.1.10:7447, tcp/192.168.1.11:7447".into(),
            ..Default::default()
        };
        let args = build_gateway_args(&profile, "127.0.0.1:19090");
        assert!(args.windows(2).any(|w| w == ["--with-sim", "false"]));
        assert!(args.windows(2).any(|w| w == ["--cipher", "aes256gcm"]));
        assert!(args.iter().any(|a| a == "--zenoh-router"));
        assert!(args
            .windows(2)
            .any(|w| w == ["--zenoh-listen", "tcp/0.0.0.0:7447"]));
        assert!(args
            .windows(2)
            .any(|w| w == ["--zenoh-connect", "tcp/192.168.1.10:7447"]));
        assert!(args
            .windows(2)
            .any(|w| w == ["--zenoh-connect", "tcp/192.168.1.11:7447"]));
    }
}
