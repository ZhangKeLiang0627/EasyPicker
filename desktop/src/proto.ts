// EasyPicker telemetry frame decoder (docs/gripper-protocol.md §9) and helper tables.

export const STATE_NAMES = ["disabled", "idle", "closing", "contact", "holding", "opening", "fault"] as const;
export const OBJECT_NAMES = ["moving", "contactOpen", "contactClose", "atTarget"] as const;
export const BLOCK_NAMES = ["none", "noSupply", "driverFault", "overtemperature", "encoder", "notCalibrated"] as const;

export const FAULT_NAMES: Record<number, string> = {
  0x00: "none",
  0x08: "overtemperature",
  0x09: "commandTimeout",
  0x0a: "undervoltage",
  0x0c: "internal",
  0x0d: "encoder",
  0x0e: "overcurrent",
};

export const FLAG_CALIBRATED = 0x01;
export const FLAG_FOC_READY = 0x02;
export const FLAG_BLOCKED = 0x04;
export const FLAG_IMU_VALID = 0x08;

export interface StatusFrame {
  kind: "status";
  seq: number;
  uptimeLow: number;
  state: number;
  object: number;
  flags: number;
  fault: number;
  block: number;
  opening: number; // 0..100 %
  currentA: number;
  forceN: number;
  busV: number;
  tempC: number;
}

export interface AttitudeFrame {
  kind: "attitude";
  seq: number;
  uptimeLow: number;
  roll: number;
  pitch: number;
  yaw: number;
  gyroDps: [number, number, number];
  accelMag: number;
}

export interface SyncFrame {
  kind: "sync";
  seq: number;
  uptimeMs: number;
  streamHz: number;
  flags: number;
}

export const LED_FRAME_MAX_LEDS = 64;

export interface LedFrame {
  kind: "led";
  seq: number;
  uptimeLow: number;
  count: number;
  /** Flat RGB triplets (3 bytes per LED), physical strip order after ledoff/ledrev. */
  rgb: Uint8Array;
}

export type TelemetryFrame = StatusFrame | AttitudeFrame | SyncFrame | LedFrame;

const dv = new DataView(new ArrayBuffer(8));

function i16(bytes: Uint8Array, offset: number): number {
  dv.setUint8(0, bytes[offset]!);
  dv.setUint8(1, bytes[offset + 1]!);
  return dv.getInt16(0, true);
}

function u16(bytes: Uint8Array, offset: number): number {
  dv.setUint8(0, bytes[offset]!);
  dv.setUint8(1, bytes[offset + 1]!);
  return dv.getUint16(0, true);
}

function u32(bytes: Uint8Array, offset: number): number {
  return (bytes[offset]! | (bytes[offset + 1]! << 8) | (bytes[offset + 2]! << 16) | (bytes[offset + 3]! << 24)) >>> 0;
}

/**
 * Frame length in bytes at bytes[offset].
 * Returns -1 for an unknown/invalid type (resync), 0 when the header is incomplete
 * (need more bytes), or the total frame length.
 */
export function frameLength(bytes: Uint8Array, offset: number): number {
  const type = bytes[offset];
  if (type === 0x01 || type === 0x02) return 18;
  if (type === 0x03) return 8;
  if (type === 0x04) {
    if (bytes.length - offset < 5) return 0;
    const count = bytes[offset + 4]!;
    if (count === 0 || count > LED_FRAME_MAX_LEDS) return -1;
    return 5 + count * 3;
  }
  return -1;
}

export function decodeFrame(bytes: Uint8Array): TelemetryFrame | null {
  if (bytes.length < 4) return null;
  const type = bytes[0]!;
  const len = frameLength(bytes, 0);
  if (len <= 0 || bytes.length < len) return null;
  const seq = bytes[1]!;
  const uptimeLow = u16(bytes, 2);
  if (type === 0x01) {
    const so = bytes[4]!;
    return {
      kind: "status",
      seq,
      uptimeLow,
      state: so & 0x0f,
      object: (so >> 4) & 0x0f,
      flags: bytes[5]!,
      fault: bytes[6]!,
      block: bytes[7]!,
      opening: u16(bytes, 8) / 100,
      currentA: i16(bytes, 10) / 1000,
      forceN: u16(bytes, 12) / 100,
      busV: u16(bytes, 14) / 1000,
      tempC: i16(bytes, 16) / 100,
    };
  }
  if (type === 0x02) {
    return {
      kind: "attitude",
      seq,
      uptimeLow,
      roll: i16(bytes, 4) / 100,
      pitch: i16(bytes, 6) / 100,
      yaw: i16(bytes, 8) / 100,
      gyroDps: [i16(bytes, 10) / 10, i16(bytes, 12) / 10, i16(bytes, 14) / 10],
      accelMag: u16(bytes, 16) / 100,
    };
  }
  if (type === 0x03) {
    return {
      kind: "sync",
      seq,
      uptimeMs: u32(bytes, 2),
      streamHz: bytes[6]!,
      flags: bytes[7]!,
    };
  }
  if (type === 0x04) {
    const count = bytes[4]!;
    return {
      kind: "led",
      seq,
      uptimeLow,
      count,
      rgb: bytes.slice(5, 5 + count * 3),
    };
  }
  return null;
}

export class TelemetryParser {
  private buffer: Uint8Array = new Uint8Array(0);
  droppedBytes = 0;

  reset(): void {
    this.buffer = new Uint8Array(0);
  }

  push(chunk: Uint8Array): TelemetryFrame[] {
    const merged = new Uint8Array(this.buffer.length + chunk.length);
    merged.set(this.buffer, 0);
    merged.set(chunk, this.buffer.length);
    this.buffer = merged;

    const frames: TelemetryFrame[] = [];
    let offset = 0;
    while (offset < this.buffer.length) {
      const len = frameLength(this.buffer, offset);
      if (len < 0) {
        // Unknown/invalid type: resynchronise byte by byte.
        this.droppedBytes += 1;
        offset += 1;
        continue;
      }
      if (len === 0) break; // incomplete LED header, wait for more bytes
      if (this.buffer.length - offset < len) break;
      const frame = decodeFrame(this.buffer.subarray(offset, offset + len));
      if (frame) {
        frames.push(frame);
      } else {
        this.droppedBytes += 1;
        offset += 1;
        continue;
      }
      offset += len;
    }
    this.buffer = this.buffer.slice(offset);
    return frames;
  }
}

export function hexToBytes(hex: string): Uint8Array {
  const out = new Uint8Array(hex.length >> 1);
  for (let i = 0; i < out.length; i++) {
    out[i] = parseInt(hex.slice(i * 2, i * 2 + 2), 16);
  }
  return out;
}

export function bytesToHex(bytes: Uint8Array): string {
  let out = "";
  for (const b of bytes) out += b.toString(16).padStart(2, "0");
  return out;
}
