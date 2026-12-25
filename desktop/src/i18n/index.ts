import { en } from "./en";
import { zh, type MessageKey } from "./zh";
import { MOD_COMBO } from "../platform";

export type { MessageKey };

export type Locale = "zh" | "en";
export type LanguagePref = "system" | Locale;

const dictionaries: Record<Locale, Record<MessageKey, string>> = { zh, en };

let currentLocale: Locale = "zh";
const listeners = new Set<() => void>();

export function getLocale(): Locale {
  return currentLocale;
}

function matchLocale(tag: string): Locale | null {
  const lower = tag.toLowerCase();
  if (lower === "zh" || lower.startsWith("zh-") || lower.startsWith("zh_")) return "zh";
  if (lower === "en" || lower.startsWith("en-") || lower.startsWith("en_")) return "en";
  return null;
}

export function resolveLocale(pref: LanguagePref): Locale {
  if (pref !== "system") return pref;
  const tags = navigator.languages && navigator.languages.length > 0 ? navigator.languages : [navigator.language];
  for (const tag of tags) {
    const matched = matchLocale(tag ?? "");
    if (matched) return matched;
  }
  return "en";
}

export function htmlLang(locale: Locale): string {
  return locale === "zh" ? "zh-CN" : "en";
}

export function setLocale(locale: Locale): void {
  const changed = locale !== currentLocale;
  currentLocale = locale;
  document.documentElement.lang = htmlLang(locale);
  if (changed) {
    for (const listener of listeners) listener();
  }
}

export function onLocaleChange(listener: () => void): void {
  listeners.add(listener);
}

function lookup(key: string): string | undefined {
  return (dictionaries[currentLocale] as Record<string, string>)[key] ?? (zh as Record<string, string>)[key];
}

export function t(key: MessageKey, vars?: Record<string, string | number>): string {
  const template = (lookup(key) ?? key).replace(/\{mod\}/g, MOD_COMBO);
  if (!vars) return template;
  return template.replace(/\{(\w+)\}/g, (whole, name: string) => {
    const value = vars[name];
    return value === undefined ? whole : String(value);
  });
}

const TEXT_ATTR = "data-i18n";
const ATTR_BINDINGS: [string, string][] = [
  ["data-i18n-title", "title"],
  ["data-i18n-placeholder", "placeholder"],
  ["data-i18n-aria-label", "aria-label"],
];

function translateKey(key: string): string | null {
  const text = lookup(key);
  if (text === undefined) {
    console.warn(`[i18n] missing key: ${key}`);
    return null;
  }
  return text.replace(/\{mod\}/g, MOD_COMBO);
}

export function applyDomI18n(root: ParentNode = document): void {
  for (const node of root.querySelectorAll<HTMLElement>(`[${TEXT_ATTR}]`)) {
    const text = translateKey(node.getAttribute(TEXT_ATTR) ?? "");
    if (text !== null) node.textContent = text;
  }
  for (const [dataAttr, attr] of ATTR_BINDINGS) {
    for (const node of root.querySelectorAll<HTMLElement>(`[${dataAttr}]`)) {
      const text = translateKey(node.getAttribute(dataAttr) ?? "");
      if (text !== null) node.setAttribute(attr, text);
    }
  }
}
