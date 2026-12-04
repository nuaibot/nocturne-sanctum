# Gothic UI Design Tokens — Nocturne Sanctum

## Visual Philosophy
- **Full-Bleed 3D Stage First:** The 3D Haunted Alchemist Study occupies `100vw × 100dvh` (`fixed inset-0 z-0`). Never cover the center of the 3D desk, astrolabe, or moonlit window with opaque modals!
- **Floating Translucent Glass HUD (`z-10`, `pointer-events-none` wrapper with `pointer-events-auto` cards):**
  - **Top Bar:** Compact brand crest (`Nocturne Sanctum`), Candle Arc indicator (`0/7`), Essence Counter, Wraiths Banished badge, Focus Mode Zen toggle (hides side panels to admire the 3D room!), and Chronicle Export button.
  - **Left Dock (`w-[310px]` max, collapsible):** Ritual Timer Dial (circular SVG progress ring, Play/Pause, Reset, Phase switcher `Focus / Short Rest / Long Rest`, Preset pills `5m / 25m / 50m`, and `Summon Wraith` + `Complete Sprint` quick actions).
  - **Right Dock (`w-[320px]` max, collapsible, 3 clean tabs):**
    - `Grimoire` (Task checklist with add/toggle/delete + focus XP)
    - `Soundscape` (4-channel Web Audio mixer sliders + Master Mute)
    - `Relics` (4 unlockable Alchemist Relics with progress thresholds & lore)

## Palette & Typography
- Display: `Cinzel` (`font-display`) for titles, phase headings, and relic names.
- Body: `Inter` (`font-sans`); Timer digits: `JetBrains Mono` (`font-mono tabular-nums`).
- Accent colors: Antique Gold (`#e5b567`), Candle Amber (`#f59e0b`), Arcane Violet (`#8b5cf6`), Rest Emerald (`#34d399`), Obsidian Glass (`rgba(19,16,29,0.82)`).
