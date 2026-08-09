import { defineConfig } from "@playwright/test";

export default defineConfig({
  testDir: "./tests/e2e",
  fullyParallel: false,
  retries: 0,
  reporter: [["line"]],
  use: {
    baseURL: "http://localhost:3000",
    trace: "retain-on-failure",
    screenshot: "only-on-failure",
  },
  webServer: {
    command: "npm run dev",
    // Vinext's Cloudflare worker listens on macOS localhost (::1), not the
    // IPv4 loopback address, even when Vite's host option is configured.
    url: "http://localhost:3000",
    reuseExistingServer: true,
    timeout: 120_000,
  },
  projects: [
    {
      name: "embedded-browser",
      use: { viewport: { width: 600, height: 890 } },
    },
    {
      name: "laptop",
      use: { viewport: { width: 1366, height: 768 } },
    },
  ],
});
