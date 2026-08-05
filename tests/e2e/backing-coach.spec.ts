import { expect, test } from "@playwright/test";

test.beforeEach(async ({ page }) => {
  await page.addInitScript(() => {
    window.localStorage.setItem("backing-coach-welcome-v1", "seen");
    window.localStorage.removeItem("backing-coach-settings-v1");
    window.localStorage.removeItem("backing-coach-history-v1");
  });
  await page.goto("/");
  await expect(page.locator(".app-shell")).toHaveAttribute(
    "data-ready",
    "true",
  );
});

test("the simulator and every primary control fit in the viewport", async ({
  page,
}) => {
  const layout = await page.evaluate(() => {
    const selectors = [
      ".workspace",
      ".simulator-card",
      ".canvas-wrap",
      ".control-rail",
      ".driving-wheel-overlay",
      ".telemetry-grid",
      ".aid-card",
      ".recovery-actions",
    ];
    return {
      viewport: { width: window.innerWidth, height: window.innerHeight },
      document: {
        width: document.documentElement.scrollWidth,
        height: document.documentElement.scrollHeight,
      },
      boxes: Object.fromEntries(
        selectors.map((selector) => {
          const rect = document.querySelector(selector)?.getBoundingClientRect();
          return [
            selector,
            rect
              ? {
                  top: rect.top,
                  right: rect.right,
                  bottom: rect.bottom,
                  left: rect.left,
                  width: rect.width,
                  height: rect.height,
                }
              : null,
          ];
        }),
      ),
    };
  });

  expect(layout.document.width).toBeLessThanOrEqual(layout.viewport.width + 1);
  expect(layout.document.height).toBeLessThanOrEqual(
    layout.viewport.height + 1,
  );
  for (const [selector, box] of Object.entries(layout.boxes)) {
    expect(box, `${selector} should exist`).not.toBeNull();
    expect(box!.left, `${selector} left edge`).toBeGreaterThanOrEqual(-1);
    expect(box!.right, `${selector} right edge`).toBeLessThanOrEqual(
      layout.viewport.width + 1,
    );
    expect(box!.top, `${selector} top edge`).toBeGreaterThanOrEqual(-1);
    expect(box!.bottom, `${selector} bottom edge`).toBeLessThanOrEqual(
      layout.viewport.height + 1,
    );
  }
  expect(layout.boxes[".canvas-wrap"]!.height).toBeGreaterThanOrEqual(230);
  expect(layout.boxes[".driving-wheel-overlay"]!.left).toBeGreaterThanOrEqual(
    layout.boxes[".canvas-wrap"]!.left,
  );
  expect(layout.boxes[".driving-wheel-overlay"]!.right).toBeLessThanOrEqual(
    layout.boxes[".canvas-wrap"]!.right,
  );
  await expect(page.getByRole("img")).toHaveAttribute(
    "aria-label",
    /shallow forward scoop; all paths track the trailer rear center/,
  );
  await expect(page.locator(".canvas-legend")).toContainText(
    "Coach path · trailer rear",
  );
});

test("a real drive cycle moves, steers, and stops on key release", async ({
  page,
}) => {
  const motion = page
    .getByRole("region", { name: "Live telemetry" })
    .locator(".telemetry-card")
    .filter({ hasText: "Motion" });
  const attemptStatus = page.getByLabel("Attempt status");
  const hitchAngle = page
    .getByRole("region", { name: "Live telemetry" })
    .locator(".telemetry-card")
    .filter({ hasText: "Hitch angle" })
    .locator("strong");
  await expect(motion).toContainText("stopped");

  await page.keyboard.down("ArrowUp");
  await expect(motion).toContainText("forward");
  await page.waitForTimeout(1_100);
  await page.keyboard.up("ArrowUp");
  await expect(motion).toContainText("stopped");
  await expect(attemptStatus).not.toContainText("0:00");

  const wheel = page.getByRole("slider", { name: "Steering wheel" });
  const box = await wheel.boundingBox();
  expect(box).not.toBeNull();
  if (!box) return;
  await page.mouse.move(box.x + box.width / 2, box.y + box.height - 8);
  await page.mouse.down();
  await page.mouse.move(box.x + 8, box.y + box.height / 2, { steps: 8 });
  await page.mouse.up();

  await page.keyboard.down("ArrowDown");
  await expect(motion).toContainText("reverse");
  await page.waitForTimeout(1_500);
  await page.keyboard.up("ArrowDown");
  await expect(motion).toContainText("stopped");
  await expect(hitchAngle).not.toHaveText("0.0°");
});

test("the steering control stays opposite the selected campsite", async ({
  page,
}) => {
  const overlay = page.getByRole("region", { name: "Steering control" });
  await expect(overlay).toHaveClass(/wheel-overlay-right/);

  await page.getByRole("button", { name: "Driver side" }).click();
  await expect(page.getByRole("button", { name: "Passenger side" })).toBeVisible();
  await expect(overlay).toHaveClass(/wheel-overlay-left/);
});

test("W and S remain forward and reverse aliases", async ({ page }) => {
  const motion = page
    .getByRole("region", { name: "Live telemetry" })
    .locator(".telemetry-card")
    .filter({ hasText: "Motion" });

  await page.keyboard.down("w");
  await expect(motion).toContainText("forward");
  await page.keyboard.up("w");
  await expect(motion).toContainText("stopped");

  await page.keyboard.down("s");
  await expect(motion).toContainText("reverse");
  await page.keyboard.up("s");
  await expect(motion).toContainText("stopped");
});

test("the steering wheel supports direct mouse input and keyboard centering", async ({
  page,
}) => {
  const wheel = page.getByRole("slider", { name: "Steering wheel" });
  const box = await wheel.boundingBox();
  expect(box).not.toBeNull();
  if (!box) return;

  await page.mouse.move(box.x + box.width / 2, box.y + box.height - 8);
  await page.mouse.down();
  await page.mouse.move(box.x + 8, box.y + box.height / 2, { steps: 8 });
  await page.mouse.up();
  await expect(wheel).not.toHaveAttribute("aria-valuenow", "0");

  await wheel.press("Home");
  await expect(wheel).toHaveAttribute("aria-valuenow", "0");
});
