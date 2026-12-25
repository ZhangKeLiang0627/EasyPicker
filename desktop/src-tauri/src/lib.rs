//! EasyPicker Twin - Tauri command layer + BLE (btleplug) bridge.

use btleplug::api::{Central, Characteristic, Manager as _, Peripheral as _, ScanFilter, WriteType};
use btleplug::platform::{Adapter, Manager, Peripheral};
use futures::StreamExt;
use serde::Serialize;
use std::sync::{Arc, Mutex};
use std::time::{Duration, SystemTime, UNIX_EPOCH};
use tauri::{AppHandle, Emitter, Manager as _, State};
use uuid::Uuid;

const UUID_CMD: &str = "7b1e2808-0002-4a11-8c3e-7069636b6572";
const UUID_REPLY: &str = "7b1e2808-0003-4a11-8c3e-7069636b6572";
const UUID_TELEMETRY: &str = "7b1e2808-0004-4a11-8c3e-7069636b6572";
const UUID_INFO: &str = "7b1e2808-0005-4a11-8c3e-7069636b6572";
const DEVICE_NAME_PREFIX: &str = "EasyPicker-";

fn now_ms() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_millis() as u64)
        .unwrap_or(0)
}

fn hex(data: &[u8]) -> String {
    let mut out = String::with_capacity(data.len() * 2);
    for b in data {
        out.push_str(&format!("{:02x}", b));
    }
    out
}

fn norm_addr(addr: &str) -> String {
    addr.chars()
        .filter(|c| c.is_ascii_hexdigit())
        .map(|c| c.to_ascii_lowercase())
        .collect()
}

/// CoreBluetooth (macOS) does not expose a MAC address: every peripheral reports
/// the zero BDAddr. Fall back to the platform identifier (a stable UUID) there so
/// device identity, storage and reconnects stay unambiguous.
fn is_zero_addr(addr: &str) -> bool {
    let n = norm_addr(addr);
    n.is_empty() || n.chars().all(|c| c == '0')
}

fn device_id(peripheral: &Peripheral) -> String {
    let addr = peripheral.address().to_string();
    if is_zero_addr(&addr) {
        peripheral.id().to_string()
    } else {
        addr
    }
}

fn same_device(peripheral: &Peripheral, address: &str) -> bool {
    let wanted = address.trim();
    if wanted.is_empty() {
        return false;
    }
    if peripheral.id().to_string().eq_ignore_ascii_case(wanted) {
        return true;
    }
    if is_zero_addr(wanted) {
        return false;
    }
    norm_addr(&peripheral.address().to_string()) == norm_addr(wanted)
}

#[derive(Clone, Serialize)]
struct BleEvent {
    kind: &'static str,
    ts: u64,
    #[serde(skip_serializing_if = "Option::is_none")]
    data: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    message: Option<String>,
}

#[derive(Clone, Serialize)]
struct DeviceInfo {
    address: String,
    name: String,
    rssi: Option<i16>,
    connected: bool,
}

#[derive(Default)]
struct Inner {
    peripheral: Option<Peripheral>,
    cmd_char: Option<Characteristic>,
    address: Option<String>,
    name: Option<String>,
    connected: bool,
    epoch: u64,
}

#[derive(Default, Clone)]
pub struct BleState {
    inner: Arc<Mutex<Inner>>,
}

async fn get_adapter() -> Result<Adapter, String> {
    let manager = Manager::new()
        .await
        .map_err(|e| format!("bluetooth manager unavailable: {e}"))?;
    let adapters = manager
        .adapters()
        .await
        .map_err(|e| format!("bluetooth adapter unavailable: {e}"))?;
    adapters
        .into_iter()
        .next()
        .ok_or_else(|| "no bluetooth adapter found (check Bluetooth is enabled)".to_string())
}

async fn scan_for(address: Option<&str>, duration_ms: u64) -> Result<Vec<Peripheral>, String> {
    let adapter = get_adapter().await?;
    adapter
        .start_scan(ScanFilter::default())
        .await
        .map_err(|e| format!("scan failed: {e}"))?;
    tokio::time::sleep(Duration::from_millis(duration_ms)).await;
    let peripherals = adapter.peripherals().await.map_err(|e| e.to_string());
    let _ = adapter.stop_scan().await;
    let peripherals = peripherals?;
    if let Some(target) = address {
        Ok(peripherals
            .into_iter()
            .filter(|p| same_device(p, target))
            .collect())
    } else {
        Ok(peripherals)
    }
}

#[tauri::command]
async fn ble_scan() -> Result<Vec<DeviceInfo>, String> {
    let peripherals = scan_for(None, 3500).await?;
    let mut devices = Vec::new();
    for peripheral in peripherals {
        let props = peripheral.properties().await.ok().flatten();
        let name = props
            .as_ref()
            .and_then(|p| p.local_name.clone())
            .unwrap_or_default();
        if !name.starts_with(DEVICE_NAME_PREFIX) {
            continue;
        }
        let rssi = props.as_ref().and_then(|p| p.rssi);
        let connected = peripheral.is_connected().await.unwrap_or(false);
        devices.push(DeviceInfo {
            address: device_id(&peripheral),
            name,
            rssi,
            connected,
        });
    }
    devices.sort_by(|a, b| b.rssi.unwrap_or(-127).cmp(&a.rssi.unwrap_or(-127)));
    Ok(devices)
}

#[tauri::command]
async fn ble_connect(
    app: AppHandle,
    state: State<'_, BleState>,
    address: String,
) -> Result<String, String> {
    // Drop any previous connection before scanning: an already connected peripheral
    // does not advertise, so a stale connection would make the scan come up empty.
    let previous = {
        let mut inner = state.inner.lock().unwrap();
        inner.epoch += 1;
        inner.connected = false;
        inner.cmd_char = None;
        inner.name = None;
        inner.peripheral.take()
    };
    if let Some(old) = previous {
        let _ = old.disconnect().await;
    }

    // Locate the peripheral (cached list first, then one fresh scan).
    let adapter = get_adapter().await?;
    let target = norm_addr(&address);
    let mut found: Option<Peripheral> = None;
    for peripheral in adapter.peripherals().await.map_err(|e| e.to_string())? {
        if same_device(&peripheral, &address) {
            found = Some(peripheral);
            break;
        }
    }
    if found.is_none() {
        for duration in [1800u64, 2800u64] {
            let list = scan_for(Some(&address), duration).await?;
            if let Some(peripheral) = list.into_iter().next() {
                found = Some(peripheral);
                break;
            }
        }
    }
    let peripheral = found.ok_or_else(|| format!("device not found: {address}"))?;

    peripheral
        .connect_with_timeout(Duration::from_secs(15))
        .await
        .map_err(|e| format!("connect failed: {e}"))?;
    peripheral
        .discover_services_with_timeout(Duration::from_secs(10))
        .await
        .map_err(|e| format!("service discovery failed: {e}"))?;

    let chars: Vec<Characteristic> = peripheral.characteristics().into_iter().collect();
    let find = |uuid: &str| -> Result<Characteristic, String> {
        let want = Uuid::parse_str(uuid).map_err(|e| e.to_string())?;
        chars
            .iter()
            .find(|c| c.uuid == want)
            .cloned()
            .ok_or_else(|| format!("characteristic missing: {uuid}"))
    };
    let cmd_char = find(UUID_CMD)?;
    let reply_char = find(UUID_REPLY)?;
    let telemetry_char = find(UUID_TELEMETRY)?;
    let info_char = find(UUID_INFO)?;

    peripheral
        .subscribe(&reply_char)
        .await
        .map_err(|e| format!("subscribe reply failed: {e}"))?;
    peripheral
        .subscribe(&telemetry_char)
        .await
        .map_err(|e| format!("subscribe telemetry failed: {e}"))?;

    let info = match peripheral.read(&info_char).await {
        Ok(bytes) => String::from_utf8_lossy(&bytes).to_string(),
        Err(e) => {
            let _ = peripheral.disconnect().await;
            return Err(format!("read info failed: {e}"));
        }
    };

    let props = peripheral.properties().await.ok().flatten();
    let name = props
        .and_then(|p| p.local_name)
        .unwrap_or_else(|| format!("EasyPicker-{}", &target[target.len().saturating_sub(6)..]));
    let id = device_id(&peripheral);

    let epoch = {
        let mut inner = state.inner.lock().unwrap();
        inner.peripheral = Some(peripheral.clone());
        inner.cmd_char = Some(cmd_char);
        inner.address = Some(id);
        inner.name = Some(name);
        inner.connected = true;
        inner.epoch += 1;
        inner.epoch
    };

    // Notification pump + disconnect monitor.
    let app_handle = app.clone();
    let inner_handle = state.inner.clone();
    let reply_uuid = Uuid::parse_str(UUID_REPLY).unwrap();
    let telemetry_uuid = Uuid::parse_str(UUID_TELEMETRY).unwrap();
    let pump_peripheral = peripheral.clone();
    tauri::async_runtime::spawn(async move {
        let mut stream = match pump_peripheral.notifications().await {
            Ok(stream) => stream,
            Err(e) => {
                let _ = app_handle.emit(
                    "ble-event",
                    BleEvent {
                        kind: "error",
                        ts: now_ms(),
                        data: None,
                        message: Some(format!("notification stream failed: {e}")),
                    },
                );
                let mut inner = inner_handle.lock().unwrap();
                if inner.epoch == epoch {
                    inner.connected = false;
                    inner.peripheral = None;
                    inner.cmd_char = None;
                }
                drop(inner);
                let _ = app_handle.emit(
                    "ble-event",
                    BleEvent {
                        kind: "disconnected",
                        ts: now_ms(),
                        data: None,
                        message: Some("notification stream failed".into()),
                    },
                );
                return;
            }
        };
        loop {
            match tokio::time::timeout(Duration::from_millis(700), stream.next()).await {
                Ok(Some(notification)) => {
                    let kind = if notification.uuid == reply_uuid {
                        "reply"
                    } else if notification.uuid == telemetry_uuid {
                        "telemetry"
                    } else {
                        continue;
                    };
                    let _ = app_handle.emit(
                        "ble-event",
                        BleEvent {
                            kind,
                            ts: now_ms(),
                            data: Some(hex(&notification.value)),
                            message: None,
                        },
                    );
                }
                Ok(None) => break,
                Err(_) => {
                    let still_connected = pump_peripheral.is_connected().await.unwrap_or(false);
                    if !still_connected {
                        break;
                    }
                }
            }
        }
        let mut inner = inner_handle.lock().unwrap();
        if inner.epoch == epoch {
            inner.connected = false;
            inner.peripheral = None;
            inner.cmd_char = None;
            inner.name = None;
            let addr = inner.address.take();
            drop(inner);
            let _ = app_handle.emit(
                "ble-event",
                BleEvent {
                    kind: "disconnected",
                    ts: now_ms(),
                    data: None,
                    message: addr,
                },
            );
        }
    });

    Ok(info)
}

#[tauri::command]
async fn ble_write(state: State<'_, BleState>, text: String) -> Result<(), String> {
    let (peripheral, cmd) = {
        let inner = state.inner.lock().unwrap();
        match (&inner.peripheral, &inner.cmd_char) {
            (Some(p), Some(c)) if inner.connected => (p.clone(), c.clone()),
            _ => return Err("not connected".to_string()),
        }
    };
    if text.as_bytes().len() > 63 {
        return Err("line too long (max 63 bytes)".to_string());
    }
    let data = text.as_bytes();
    match peripheral
        .write(&cmd, data, WriteType::WithoutResponse)
        .await
    {
        Ok(()) => Ok(()),
        Err(first) => peripheral
            .write(&cmd, data, WriteType::WithResponse)
            .await
            .map_err(|second| format!("write failed: {first} / {second}")),
    }
}

#[tauri::command]
async fn ble_disconnect(app: AppHandle, state: State<'_, BleState>) -> Result<(), String> {
    let (old, addr) = {
        let mut inner = state.inner.lock().unwrap();
        inner.epoch += 1;
        inner.connected = false;
        inner.cmd_char = None;
        inner.name = None;
        (inner.peripheral.take(), inner.address.take())
    };
    if let Some(peripheral) = old {
        let _ = peripheral.disconnect().await;
    }
    let _ = app.emit(
        "ble-event",
        BleEvent {
            kind: "disconnected",
            ts: now_ms(),
            data: None,
            message: addr,
        },
    );
    Ok(())
}

fn user_home() -> Result<std::path::PathBuf, String> {
    std::env::var("USERPROFILE")
        .or_else(|_| std::env::var("HOME"))
        .map(std::path::PathBuf::from)
        .map_err(|_| "cannot locate user home".to_string())
}

fn resolve_export_dir(folder: &str, custom_dir: Option<&str>) -> Result<std::path::PathBuf, String> {
    let trimmed = custom_dir.unwrap_or("").trim().trim_matches('"').trim();
    if trimmed.is_empty() {
        return Ok(user_home()?.join("Documents").join("EasyPicker").join(folder));
    }
    let dir = match trimmed.strip_prefix('~') {
        Some(rest) => user_home()?.join(rest.trim_start_matches(['/', '\\'])),
        None => std::path::PathBuf::from(trimmed),
    };
    if !dir.is_absolute() {
        return Err(format!("导出路径必须是绝对路径：{trimmed}"));
    }
    Ok(dir)
}

fn save_user_file(
    folder: &str,
    custom_dir: Option<&str>,
    filename: &str,
    content: &str,
) -> Result<String, String> {
    let safe: String = filename
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '-' || c == '_' || c == '.' {
                c
            } else {
                '_'
            }
        })
        .collect();
    if safe.is_empty() {
        return Err("empty filename".into());
    }
    let dir = resolve_export_dir(folder, custom_dir)?;
    std::fs::create_dir_all(&dir).map_err(|e| format!("mkdir failed: {e}"))?;
    let path = dir.join(safe);
    std::fs::write(&path, content).map_err(|e| format!("write failed: {e}"))?;
    Ok(path.to_string_lossy().to_string())
}

#[tauri::command]
fn recording_save(filename: String, content: String, dir: Option<String>) -> Result<String, String> {
    save_user_file("recordings", dir.as_deref(), &filename, &content)
}

#[tauri::command]
fn export_save(filename: String, content: String, dir: Option<String>) -> Result<String, String> {
    save_user_file("exports", dir.as_deref(), &filename, &content)
}

#[tauri::command]
fn window_set_theme(window: tauri::WebviewWindow, theme: String) -> Result<(), String> {
    let next = match theme.as_str() {
        "light" => Some(tauri::Theme::Light),
        "dark" => Some(tauri::Theme::Dark),
        _ => None,
    };
    window.set_theme(next).map_err(|e| e.to_string())
}

#[cfg_attr(mobile, tauri::mobile_entry_point)]
pub fn run() {
    tauri::Builder::default()
        .plugin(tauri_plugin_dialog::init())
        .manage(BleState::default())
        .invoke_handler(tauri::generate_handler![
            ble_scan,
            ble_connect,
            ble_write,
            ble_disconnect,
            recording_save,
            export_save,
            window_set_theme
        ])
        // The window starts hidden (backgroundColor matches the app) and is revealed
        // only once the page has loaded, so cold starts never flash white/blank.
        .on_page_load(|webview, payload| {
            if payload.event() == tauri::webview::PageLoadEvent::Finished {
                let window = webview.window();
                let _ = window.show();
                let _ = window.set_focus();
            }
        })
        .setup(|app| {
            // Safety net: reveal the window even if the page-load event never arrives
            // (e.g. WebView2 renderer could not be created).
            let handle = app.handle().clone();
            std::thread::spawn(move || {
                std::thread::sleep(std::time::Duration::from_secs(6));
                if let Some(window) = handle.get_webview_window("main") {
                    let _ = window.show();
                }
            });
            Ok(())
        })
        .run(tauri::generate_context!())
        .expect("error while running EasyPicker Twin");
}
