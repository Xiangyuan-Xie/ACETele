import react from '@vitejs/plugin-react'
import { defineConfig } from 'vite'

export default defineConfig({
  plugins: [react()],
  build: {
    outDir: '../src/acetele/apps/web/static',
    emptyOutDir: true,
    license: { fileName: 'THIRD_PARTY_LICENSES.md' },
    target: 'es2022',
    chunkSizeWarningLimit: 850,
    rollupOptions: {
      output: {
        manualChunks: {
          viewer: ['three', 'urdf-loader', 'three-viewport-gizmo'],
          ui: ['react-dom/client', '@mantine/core'],
          chart: ['uplot'],
        },
      },
    },
  },
})
