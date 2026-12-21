import react from '@vitejs/plugin-react'
import { defineConfig } from 'vite'

// https://vite.dev/config/
export default defineConfig({
  // Project pages serve from /<repo>/; Vercel and local preview stay at root.
  base: process.env.GITHUB_PAGES ? '/aether-lab/' : '/',
  plugins: [react()],
})
