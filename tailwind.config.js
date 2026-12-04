/** @type {import('tailwindcss').Config} */
export default {
  content: ['./index.html', './src/**/*.{ts,tsx}'],
  theme: {
    extend: {
      fontFamily: {
        display: ['"Cinzel"', 'Georgia', 'serif'],
        sans: ['"Inter"', 'system-ui', 'sans-serif'],
        mono: ['"JetBrains Mono"', 'monospace'],
      },
      colors: {
        sanctum: {
          obsidian: '#09070f',
          stone: '#13101d',
          plum: '#1e162e',
          gold: '#e5b567',
          amber: '#f59e0b',
          violet: '#8b5cf6',
          emerald: '#34d399',
          crimson: '#f43f5e',
          parchment: '#f3ead8',
        },
      },
      boxShadow: {
        grimoire: '0 12px 40px rgba(0, 0, 0, 0.65), inset 0 1px 0 rgba(229, 181, 103, 0.22)',
        candle: '0 0 24px rgba(245, 158, 11, 0.35)',
      },
    },
  },
  plugins: [],
};
