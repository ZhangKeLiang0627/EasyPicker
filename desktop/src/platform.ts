// Platform differences that surface in the UI: shortcut modifier label and
// how a BLE device identifier is shown (macOS uses a CoreBluetooth UUID
// instead of a MAC address).

export const isMac = /mac/i.test(
  (navigator as Navigator & { userAgentData?: { platform?: string } }).userAgentData?.platform ||
    navigator.platform ||
    navigator.userAgent,
);

export const MOD_COMBO = isMac ? "⌘," : "Ctrl+,";

const UUID_RE = /^[0-9a-f]{8}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{12}$/i;

/** Display form of a device identifier; storage and reconnects keep the full value. */
export function shortDeviceId(address: string): string {
  if (!UUID_RE.test(address)) return address;
  return address.slice(0, 8).toUpperCase();
}