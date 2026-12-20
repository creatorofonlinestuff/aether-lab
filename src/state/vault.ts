export type ThemeId = 'midnight' | 'parchment';
export type UiMode = 'observer' | 'planner' | 'gnc';

export interface DockingScore {
  score: number;
  at: number;
  note: string;
}

export interface VaultData {
  schemaVersion: number;
  theme: ThemeId;
  mode: UiMode;
  burnScripts: string[];
  dockingScores: DockingScore[];
  savedAt: number;
}

export const VAULT_KEY = 'aetherlab.mission.vault';
export const SCHEMA_VERSION = 2;

export interface VaultStorage {
  getItem(key: string): string | null;
  setItem(key: string, value: string): void;
  removeItem(key: string): void;
}

export function defaultVault(): VaultData {
  return {
    schemaVersion: SCHEMA_VERSION,
    theme: 'midnight',
    mode: 'planner',
    burnScripts: [],
    dockingScores: [],
    savedAt: 0,
  };
}

function migrate(raw: Record<string, unknown>): VaultData {
  const base = defaultVault();
  if (typeof raw.theme === 'string' && (raw.theme === 'midnight' || raw.theme === 'parchment')) {
    base.theme = raw.theme;
  }
  if (typeof raw.mode === 'string' && ['observer', 'planner', 'gnc'].includes(raw.mode)) {
    base.mode = raw.mode as UiMode;
  }
  if (Array.isArray(raw.burnScripts)) {
    base.burnScripts = raw.burnScripts.filter((s): s is string => typeof s === 'string').slice(0, 40);
  }
  if (Array.isArray(raw.dockingScores)) {
    base.dockingScores = raw.dockingScores
      .filter((s): s is Record<string, unknown> => !!s && typeof s === 'object' && typeof (s as Record<string, unknown>).score === 'number')
      .map((s) => ({ score: Number(s.score), at: Number(s.at) || 0, note: String(s.note ?? '') }))
      .slice(0, 20);
  }
  base.savedAt = typeof raw.savedAt === 'number' ? raw.savedAt : Date.now();
  return base;
}

/** Read the vault; corrupt JSON or unknown schemas heal back to a valid document. */
export function loadVault(storage?: VaultStorage): VaultData {
  const store = storage ?? (typeof localStorage !== 'undefined' ? localStorage : null);
  if (!store) return defaultVault();
  try {
    const raw = store.getItem(VAULT_KEY);
    if (!raw) return defaultVault();
    const parsed = JSON.parse(raw) as Record<string, unknown>;
    if (!parsed || typeof parsed !== 'object' || Array.isArray(parsed)) return defaultVault();
    if (parsed.schemaVersion !== SCHEMA_VERSION) {
      const migrated = migrate(parsed);
      saveVault(migrated, store);
      return migrated;
    }
    return migrate(parsed);
  } catch {
    return defaultVault();
  }
}

/** Merge a patch into the vault, surviving quota errors and private-mode storage. */
export function saveVault(patch: Partial<VaultData>, storage?: VaultStorage): VaultData {
  const store = storage ?? (typeof localStorage !== 'undefined' ? localStorage : null);
  const current = loadVault(store ?? undefined);
  const next: VaultData = { ...current, ...patch, schemaVersion: SCHEMA_VERSION, savedAt: Date.now() };
  if (!store) return next;
  try {
    store.setItem(VAULT_KEY, JSON.stringify(next));
  } catch {
    /* quota exceeded or storage blocked - state stays in memory */
  }
  return next;
}
