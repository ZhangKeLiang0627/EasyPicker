// Thin bridge over Tauri commands/events (Rust side owns btleplug).

import { invoke } from "@tauri-apps/api/core";
import { listen, type UnlistenFn } from "@tauri-apps/api/event";
import { open } from "@tauri-apps/plugin-dialog";

export interface DeviceInfo {
  address: string;
  name: string;
  rssi: number | null;
  connected: boolean;
}

export interface BleEvent {
  kind: "reply" | "telemetry" | "disconnected" | "error";
  ts: number;
  data?: string; // hex payload
  message?: string;
}

export const isTauri = typeof (window as unknown as { __TAURI_INTERNALS__?: unknown }).__TAURI_INTERNALS__ !== "undefined";

export const bridge = {
  isTauri,

  scan(): Promise<DeviceInfo[]> {
    if (!isTauri) return Promise.reject(new Error("BLE bridge requires the Tauri runtime"));
    return invoke<DeviceInfo[]>("ble_scan");
  },

  connect(address: string): Promise<string> {
    if (!isTauri) return Promise.reject(new Error("BLE bridge requires the Tauri runtime"));
    return invoke<string>("ble_connect", { address });
  },

  write(text: string): Promise<void> {
    if (!isTauri) return Promise.reject(new Error("BLE bridge requires the Tauri runtime"));
    return invoke<void>("ble_write", { text });
  },

  disconnect(): Promise<void> {
    if (!isTauri) return Promise.resolve();
    return invoke<void>("ble_disconnect");
  },

  saveRecording(filename: string, content: string, dir = ""): Promise<string> {
    if (!isTauri) return Promise.reject(new Error("saveRecording requires the Tauri runtime"));
    return invoke<string>("recording_save", { filename, content, dir: dir || null });
  },

  exportFile(filename: string, content: string, dir = ""): Promise<string> {
    if (!isTauri) return Promise.reject(new Error("exportFile requires the Tauri runtime"));
    return invoke<string>("export_save", { filename, content, dir: dir || null });
  },

  async pickDirectory(title: string, defaultPath = ""): Promise<string | null> {
    if (!isTauri) return null;
    const picked = await open({
      directory: true,
      multiple: false,
      title,
      defaultPath: defaultPath || undefined,
    });
    return typeof picked === "string" ? picked : null;
  },

  setWindowTheme(theme: "light" | "dark"): Promise<void> {
    if (!isTauri) return Promise.resolve();
    return invoke<void>("window_set_theme", { theme });
  },

  onEvent(callback: (event: BleEvent) => void): Promise<UnlistenFn> {
    if (!isTauri) return Promise.resolve(() => undefined);
    return listen<BleEvent>("ble-event", (event) => callback(event.payload));
  },
};
