import assert from "node:assert/strict";
import { readFile, readdir } from "node:fs/promises";
import test from "node:test";

const templateRoot = new URL("../", import.meta.url);

async function render() {
  const workerUrl = new URL("../dist/server/index.js", import.meta.url);
  workerUrl.searchParams.set("test", `${process.pid}-${Date.now()}`);
  const { default: worker } = await import(workerUrl.href);

  return worker.fetch(
    new Request("http://localhost/", {
      headers: { accept: "text/html" },
    }),
    {
      ASSETS: {
        fetch: async () => new Response("Not found", { status: 404 }),
      },
    },
    {
      waitUntil() {},
      passThroughOnException() {},
    },
  );
}

test("server-renders the Backing Coach shell", async () => {
  const response = await render();
  assert.equal(response.status, 200);
  assert.match(response.headers.get("content-type") ?? "", /^text\/html\b/i);

  const html = await response.text();
  assert.match(
    html,
    /<title>Backing Coach — Trailer backing practice<\/title>/i,
  );
  assert.match(html, /Backing Coach/);
  assert.match(
    html,
    /Practice the geometry before you reach the campsite\./,
  );
  assert.match(html, /Guided/);
  assert.match(html, /Unassisted/);
  assert.match(html, /aria-label="Top-down driver side campsite\./);
  assert.match(html, /data-ready="false"/);
  assert.match(
    html,
    /property="og:image" content="http:\/\/localhost(?::3000)?\/og\.png"/,
  );
  assert.match(
    html,
    /name="twitter:card" content="summary_large_image"/,
  );
  assert.doesNotMatch(html, /codex-preview/i);
  assert.doesNotMatch(html, /react-loading-skeleton/i);
  assert.doesNotMatch(html, /Your site is taking shape/i);
});

test("hides side-dependent simulator content until saved settings load", async () => {
  const css = await readFile(
    new URL("../app/globals.css", import.meta.url),
    "utf8",
  );
  assert.match(
    css,
    /\.app-shell\[data-ready="false"\][^{]*\{[^}]*visibility:\s*hidden/s,
  );
});

test("uses the trailer rear as one continuous coach-path observable", async () => {
  const app = await readFile(
    new URL("../app/BackingCoachApp.tsx", import.meta.url),
    "utf8",
  );
  assert.doesNotMatch(
    app,
    /polyline\(\s*options\.ghost\.setupTruck/s,
    "a truck-axle setup trace must not masquerade as the start of the trailer-rear coach path",
  );
  assert.doesNotMatch(app, />\s*Setup truck\s*</);
  assert.match(
    app,
    /setup:\s*setupSamples\.map\(\(sample\)\s*=>\s*sample\.trailerRearCenter\)/s,
  );
  assert.match(
    app,
    /backing:\s*maneuverSamples\.map\(\s*\(sample\)\s*=>\s*sample\.trailerRearCenter/s,
  );
});

test("removes the disposable starter preview", async () => {
  const [page, layout, packageJson] = await Promise.all([
    readFile(new URL("../app/page.tsx", import.meta.url), "utf8"),
    readFile(new URL("../app/layout.tsx", import.meta.url), "utf8"),
    readFile(new URL("../package.json", import.meta.url), "utf8"),
  ]);

  assert.match(page, /<BackingCoachApp \/>/);
  assert.match(layout, /Backing Coach — Trailer backing practice/);
  assert.doesNotMatch(packageJson, /react-loading-skeleton/);
  assert.doesNotMatch(page, /SkeletonPreview|codex-preview/);
  assert.doesNotMatch(layout, /SkeletonPreview|codex-preview/);

  assert.deepEqual(
    await readdir(new URL("app/_sites-preview", templateRoot)),
    [],
  );
});
