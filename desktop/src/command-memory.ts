// Persistent quick commands (favourites) and command-line history.

export interface CommandMemory {
  quick: string[];
  history: string[];
}

const QUICK_KEY = "easypicker.quickCommands.v1";
const HISTORY_KEY = "easypicker.cmdHistory.v1";
export const QUICK_MAX = 16;
export const HISTORY_MAX = 50;
export const CMD_MAX = 63;

function cleanList(value: unknown, max: number): string[] {
  if (!Array.isArray(value)) return [];
  const result: string[] = [];
  for (const item of value) {
    if (typeof item !== "string") continue;
    const text = item.trim();
    if (!text || text.length > CMD_MAX || result.includes(text)) continue;
    result.push(text);
    if (result.length >= max) break;
  }
  return result;
}

export function loadCommandMemory(): CommandMemory {
  const memory: CommandMemory = { quick: [], history: [] };
  try {
    const rawQuick = localStorage.getItem(QUICK_KEY);
    if (rawQuick) memory.quick = cleanList(JSON.parse(rawQuick), QUICK_MAX);
    const rawHistory = localStorage.getItem(HISTORY_KEY);
    if (rawHistory) memory.history = cleanList(JSON.parse(rawHistory), HISTORY_MAX);
  } catch {
    /* ignore corrupt preferences */
  }
  return memory;
}

export function saveQuickCommands(list: string[]): void {
  try {
    localStorage.setItem(QUICK_KEY, JSON.stringify(list.slice(0, QUICK_MAX)));
  } catch {
    /* ignore quota / privacy mode */
  }
}

export function saveHistory(list: string[]): void {
  try {
    localStorage.setItem(HISTORY_KEY, JSON.stringify(list.slice(-HISTORY_MAX)));
  } catch {
    /* ignore quota / privacy mode */
  }
}

export function isSecretCommand(command: string): boolean {
  return /^!UNLOCK\b/i.test(command.trim());
}

export function pushHistory(list: string[], command: string): string[] {
  const text = command.trim();
  if (!text || isSecretCommand(text)) return list;
  if (list[list.length - 1] === text) return list;
  const next = [...list, text];
  return next.length > HISTORY_MAX ? next.slice(next.length - HISTORY_MAX) : next;
}

export function addQuickCommand(list: string[], command: string): { list: string[]; added: boolean; reason?: string } {
  const text = command.trim();
  if (!text) return { list, added: false, reason: "empty" };
  if (text.length > CMD_MAX) return { list, added: false, reason: "toolong" };
  if (list.includes(text)) return { list, added: false, reason: "duplicate" };
  if (list.length >= QUICK_MAX) return { list, added: false, reason: "full" };
  return { list: [...list, text], added: true };
}
