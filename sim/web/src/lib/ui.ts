import { useEffect, useState, useSyncExternalStore } from "react";

// ---------------------------------------------------------------- hash router

export type Route = { page: "live" } | { page: "library" } | { page: "replay"; id: string | null };

export function parseRoute(hash: string): Route {
  const parts = hash.replace(/^#\/?/, "").split("/").filter(Boolean).map(decodeURIComponent);
  if (parts[0] === "library") return { page: "library" };
  if (parts[0] === "replay") return { page: "replay", id: parts[1] ?? null };
  return { page: "live" };
}

export function useRoute(): Route {
  const [hash, setHash] = useState(location.hash);
  useEffect(() => {
    const on = () => setHash(location.hash);
    window.addEventListener("hashchange", on);
    return () => window.removeEventListener("hashchange", on);
  }, []);
  return parseRoute(hash);
}

export const go = (path: string) => {
  location.hash = path;
};

// ---------------------------------------------------------------- toasts

export interface Toast {
  id: number;
  text: string;
  kind: "info" | "error";
}

let toasts: Toast[] = [];
let toastId = 0;
const toastListeners = new Set<() => void>();
const emit = () => toastListeners.forEach((l) => l());

export function toast(text: string, kind: Toast["kind"] = "info") {
  const t = { id: toastId++, text, kind };
  toasts = [...toasts, t].slice(-4);
  emit();
  window.setTimeout(() => {
    toasts = toasts.filter((x) => x.id !== t.id);
    emit();
  }, kind === "error" ? 6000 : 3000);
}

export function useToasts() {
  return useSyncExternalStore(
    (fn) => {
      toastListeners.add(fn);
      return () => toastListeners.delete(fn);
    },
    () => toasts,
  );
}

// ---------------------------------------------------------------- theme

export function useTheme(): [string, () => void] {
  const [theme, setTheme] = useState(() => localStorage.getItem("ward-theme") ?? (matchMedia("(prefers-color-scheme: dark)").matches ? "dark" : "light"));
  useEffect(() => {
    document.documentElement.dataset.theme = theme;
    localStorage.setItem("ward-theme", theme);
  }, [theme]);
  return [theme, () => setTheme((t) => (t === "dark" ? "light" : "dark"))];
}
