import react from '@vitejs/plugin-react'
import { defineConfig } from 'vite'

// https://vite.dev/config/
export default defineConfig({
  // Project pages serve from /<repo>/; Vercel and local preview stay at root.
  base: process.env.GITHUB_PAGES ? '/aether-lab/' : '/',
  plugins: [react()],
  build: {
    // The WebGL mission-control bundle ships Three.js plus the full physics
    // core in one entry chunk; the default 500 kB advisory is below its floor.
    chunkSizeWarningLimit: 1700,
  },
})
