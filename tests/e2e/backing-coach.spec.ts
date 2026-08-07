import { expect, test, type Page } from "@playwright/test";

async function expandDrivingDetails(page: Page) {
  const toggle = page.getByRole("button", { name: "Show details" });
  await expect(toggle).toHaveAttribute("aria-expanded", "false");
  await toggle.click();
  await expect(
    page.getByRole("complementary", { name: "Driving controls" }),
  ).toBeVisible();
}

async function selectDriveDirection(
  page: Page,
  direction: "forward" | "reverse" | "stop",
) {
  const label =
    direction === "forward"
      ? "Drive forward"
      : direction === "reverse"
        ? "Drive reverse"
        : "Stop driving";
  await page.getByRole("button", { name: label, exact: true }).click();
}

async function selectDriveSpeed(
  page: Page,
  speed: "creep" | "fast",
) {
  await page
    .getByRole("button", {
      name: speed === "fast" ? "Fast speed" : "Creep speed",
      exact: true,
    })
    .click();
}

async function installBatchedAnimationFrames(
  page: Page,
  frameDurationMs: number,
) {
  await page.addInitScript((logicalFrameDurationMs) => {
    let nextFrameId = 1;
    let logicalTime = performance.now();
    let flushScheduled = false;
    const callbacks = new Map<number, FrameRequestCallback>();
    const channel = new MessageChannel();
    const scheduleFlush = () => {
      if (flushScheduled) return;
      flushScheduled = true;
      channel.port2.postMessage(undefined);
    };
    const flush = () => {
      flushScheduled = false;
      logicalTime += logicalFrameDurationMs;
      const frameCallbacks = [...callbacks.values()];
      callbacks.clear();
      for (const callback of frameCallbacks) callback(logicalTime);
      if (callbacks.size > 0) scheduleFlush();
    };
    channel.port1.onmessage = flush;
    window.requestAnimationFrame = (callback: FrameRequestCallback) => {
      const frameId = nextFrameId;
      nextFrameId += 1;
      callbacks.set(frameId, callback);
      scheduleFlush();
      return frameId;
    };
    window.cancelAnimationFrame = (frameId: number) => {
      callbacks.delete(frameId);
    };
  }, frameDurationMs);
}

test.beforeEach(async ({ page }) => {
  await page.addInitScript(() => {
    window.localStorage.setItem("backing-coach-welcome-v1", "seen");
  });
  await page.goto("/");
  await expect(page.locator(".app-shell")).toHaveAttribute(
    "data-ready",
    "true",
    { timeout: 20_000 },
  );
});

test("the simulator fits with supporting controls collapsed by default", async ({
  page,
}) => {
  const layout = await page.evaluate(() => {
    const selectors = [
      ".workspace",
      ".simulator-card",
      ".canvas-wrap",
      ".driving-wheel-overlay",
    ];
    return {
      viewport: { width: window.innerWidth, height: window.innerHeight },
      setupRibbon: (() => {
        const ribbon = document.querySelector(".setup-ribbon");
        const rect = ribbon?.getBoundingClientRect();
        return ribbon && rect
          ? {
              height: rect.height,
              clientWidth: ribbon.clientWidth,
              scrollWidth: ribbon.scrollWidth,
            }
          : null;
      })(),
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
  expect(layout.setupRibbon).not.toBeNull();
  expect(layout.setupRibbon!.height).toBeLessThanOrEqual(60);
  expect(layout.setupRibbon!.scrollWidth).toBeLessThanOrEqual(
    layout.setupRibbon!.clientWidth + 1,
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
  await expect(
    page.getByRole("complementary", { name: "Driving controls" }),
  ).toBeHidden();
  await expect(
    page.getByRole("button", { name: "Show details" }),
  ).toHaveAttribute("aria-expanded", "false");
  await expect(
    page.getByRole("img", {
      name: /Top-down .* campsite/,
    }),
  ).toHaveAttribute(
    "aria-label",
    /coach and prediction paths continuously track the trailer rear center/i,
  );
  await expect(page.locator(".canvas-legend")).not.toContainText("Setup truck");
  await expect(page.locator(".canvas-legend")).toContainText("Coach rear");
});

test("the steering control fits inside a short phone viewport", async ({
  page,
}, testInfo) => {
  test.skip(
    testInfo.project.name !== "embedded-browser",
    "The phone layout needs one compact browser project.",
  );
  await page.setViewportSize({ width: 320, height: 568 });
  await page.reload();
  await expect(page.locator(".app-shell")).toHaveAttribute(
    "data-ready",
    "true",
    { timeout: 20_000 },
  );

  const layout = await page.evaluate(() => {
    const canvas = document.querySelector(".canvas-wrap");
    const panel = document.querySelector(".driving-wheel-overlay");
    const wheel = document.querySelector(".steering-wheel-hitbox");
    const canvasRect = canvas?.getBoundingClientRect();
    const panelRect = panel?.getBoundingClientRect();
    const wheelRect = wheel?.getBoundingClientRect();
    return {
      canvas: canvasRect
        ? {
            top: canvasRect.top,
            right: canvasRect.right,
            bottom: canvasRect.bottom,
            left: canvasRect.left,
          }
        : null,
      panel: panelRect
        ? {
            top: panelRect.top,
            right: panelRect.right,
            bottom: panelRect.bottom,
            left: panelRect.left,
            clientHeight: panel?.clientHeight ?? 0,
            scrollHeight: panel?.scrollHeight ?? 0,
          }
        : null,
      wheelWidth: wheelRect?.width ?? 0,
    };
  });

  expect(layout.canvas).not.toBeNull();
  expect(layout.panel).not.toBeNull();
  expect(layout.panel!.top).toBeGreaterThanOrEqual(layout.canvas!.top + 6);
  expect(layout.panel!.bottom).toBeLessThanOrEqual(layout.canvas!.bottom - 6);
  expect(layout.panel!.left).toBeGreaterThanOrEqual(layout.canvas!.left + 6);
  expect(layout.panel!.right).toBeLessThanOrEqual(layout.canvas!.right - 6);
  expect(layout.panel!.scrollHeight).toBeLessThanOrEqual(
    layout.panel!.clientHeight,
  );
  expect(layout.wheelWidth).toBeGreaterThanOrEqual(112);
});

test("practice controls remain fully readable in the embedded browser", async ({
  page,
}) => {
  await page.setViewportSize({ width: 643, height: 890 });
  await page.reload();
  await expect(page.locator(".app-shell")).toHaveAttribute(
    "data-ready",
    "true",
    { timeout: 20_000 },
  );

  const controls = await page.locator(".ribbon-select select").evaluateAll(
    (selects) =>
      selects.map((select) => {
        const element = select as HTMLSelectElement;
        const style = getComputedStyle(element);
        const canvas = document.createElement("canvas");
        const context = canvas.getContext("2d");
        if (context) context.font = style.font;
        const label =
          element.selectedOptions[0]?.textContent?.trim() ?? "";
        return {
          label,
          availableWidth: element.clientWidth,
          labelWidth: context?.measureText(label).width ?? 0,
          appearance: style.appearance,
        };
      }),
  );

  expect(controls[0]?.label).toBe("Guided");
  expect(controls[1]?.label).toBe("Learn");
  expect(["Passenger side", "Driver side"]).toContain(
    controls[2]?.label,
  );
  expect(controls[3]?.label).toBe("Fast");
  for (const control of controls) {
    expect(control.appearance).toBe("none");
    expect(control.availableWidth).toBeGreaterThan(
      control.labelWidth + 2,
    );
  }
});

test("supporting controls expand within the viewport and collapse again", async ({
  page,
}) => {
  await expandDrivingDetails(page);
  const layout = await page.evaluate(() => {
    const selectors = [
      ".control-rail",
      ".telemetry-grid",
      ".aid-card",
      ".recovery-actions",
    ];
    return {
      viewport: { width: window.innerWidth, height: window.innerHeight },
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
                }
              : null,
          ];
        }),
      ),
    };
  });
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

  const hide = page.getByRole("button", { name: "Hide details" });
  await expect(hide).toHaveAttribute("aria-expanded", "true");
  await hide.click();
  await expect(
    page.getByRole("complementary", { name: "Driving controls" }),
  ).toBeHidden();
});

test("driving instructions and attempt actions use the compact control surfaces", async ({
  page,
}) => {
  const steeringControl = page.getByLabel("Steering control");
  const practiceSetup = page.getByLabel("Practice setup");

  await expect(
    steeringControl.getByRole("group", { name: "Drive direction" }),
  ).toBeVisible();
  await expect(
    steeringControl.getByRole("group", { name: "Drive speed" }),
  ).toBeVisible();
  await expect(
    steeringControl.getByRole("button", { name: "Stop driving" }),
  ).toHaveAttribute("aria-pressed", "true");
  await expect(
    practiceSetup.getByRole("button", { name: "Watch guided demo" }),
  ).toBeVisible();
  await expect(page.locator(".simulator-footer")).toHaveCount(0);
});

test("the GX 550 is the default rig and the F-150 remains selectable", async ({
  page,
}) => {
  const canvas = page.getByRole("img", { name: /Top-down/ });
  const countCanvasColour = async (rgb: readonly [number, number, number]) =>
    canvas.evaluate((element, requestedRgb) => {
      const context = (element as HTMLCanvasElement).getContext("2d");
      if (!context) return 0;
      const pixels = context.getImageData(
        0,
        0,
        context.canvas.width,
        context.canvas.height,
      ).data;
      let matches = 0;
      for (let index = 0; index < pixels.length; index += 4) {
        if (
          pixels[index] === requestedRgb[0] &&
          pixels[index + 1] === requestedRgb[1] &&
          pixels[index + 2] === requestedRgb[2]
        ) {
          matches += 1;
        }
      }
      return matches;
    }, rgb);

  await page.getByRole("button", { name: "Rig setup" }).click();
  const gxPreset = page.getByRole("button", {
    name: /2026 Lexus GX 550.*2021 Expedition 2\.0/,
  });
  const f150Preset = page.getByRole("button", {
    name: /2017 F-150.*2021 Expedition 2\.0/,
  });

  await expect(gxPreset).toHaveClass(/selected/);
  await expect(
    canvas,
  ).toHaveAttribute("data-vehicle-style", "suv");
  expect(await countCanvasColour([140, 143, 139])).toBeGreaterThan(10);
  await expect(page.getByLabel("Truck wheelbase")).toHaveValue("112.2");
  await f150Preset.click();
  await expect(f150Preset).toHaveClass(/selected/);
  await expect(page.getByLabel("Truck wheelbase")).toHaveValue("145");
  await page.getByRole("button", { name: "Apply rig" }).click();
  await expect(page.locator(".rig-chip")).toContainText("2017 F-150");
  await expect(
    canvas,
  ).toHaveAttribute("data-vehicle-style", "pickup");
  expect(await countCanvasColour([45, 82, 108])).toBeGreaterThan(10);
  await page.reload();
  await page.getByRole("button", { name: "Rig setup" }).click();
  await expect(f150Preset).toHaveClass(/selected/);
});

test("the steering control grows to use available laptop space", async ({
  page,
}, testInfo) => {
  test.skip(testInfo.project.name !== "laptop");
  await page.setViewportSize({ width: 851, height: 890 });

  const canvas = await page.locator(".canvas-wrap").boundingBox();
  const control = await page.locator(".driving-wheel-overlay").boundingBox();
  const wheel = await page
    .getByRole("slider", { name: "Steering wheel" })
    .boundingBox();

  expect(canvas).not.toBeNull();
  expect(control).not.toBeNull();
  expect(wheel).not.toBeNull();
  if (!canvas || !control || !wheel) return;

  expect(control.width).toBeGreaterThanOrEqual(250);
  expect(control.width).toBeLessThanOrEqual(285);
  expect(wheel.width).toBeGreaterThanOrEqual(220);
  expect(control.x).toBeGreaterThanOrEqual(canvas.x);
  expect(control.x + control.width).toBeLessThanOrEqual(
    canvas.x + canvas.width,
  );
  expect(control.y).toBeGreaterThanOrEqual(canvas.y);
  expect(control.y + control.height).toBeLessThanOrEqual(
    canvas.y + canvas.height,
  );
});

test("a real drive cycle moves, steers, and stops with latched controls", async ({
  page,
}) => {
  await expandDrivingDetails(page);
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

  await selectDriveDirection(page, "forward");
  await expect(motion).toContainText("forward");
  await page.waitForTimeout(1_100);
  await expect(motion).toContainText("forward");
  await selectDriveDirection(page, "stop");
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

  await selectDriveDirection(page, "reverse");
  await expect(motion).toContainText("reverse");
  await page.waitForTimeout(1_500);
  await selectDriveDirection(page, "stop");
  await expect(motion).toContainText("stopped");
  await expect(hitchAngle).not.toHaveText("0.0°");
});

test("the steering control stays opposite the selected campsite", async ({
  page,
}) => {
  const overlay = page.getByRole("region", { name: "Steering control" });
  await expect(overlay).toHaveClass(/wheel-overlay-right/);

  const campsiteSide = page.getByLabel("Campsite side");
  await campsiteSide.selectOption("passenger");
  await expect(campsiteSide).toHaveValue("passenger");
  await expect(overlay).toHaveClass(/wheel-overlay-left/);
});

test("keyboard driving bindings are removed", async ({ page }) => {
  await expandDrivingDetails(page);
  const motion = page
    .getByRole("region", { name: "Live telemetry" })
    .locator(".telemetry-card")
    .filter({ hasText: "Motion" });

  for (const key of ["w", "s", "ArrowUp", "ArrowDown"]) {
    await page.keyboard.press(key);
    await expect(motion).toContainText("stopped");
  }
});

test("creep and fast remain selected until explicitly changed", async ({
  page,
}) => {
  await expandDrivingDetails(page);
  const motion = page
    .getByRole("region", { name: "Live telemetry" })
    .locator(".telemetry-card")
    .filter({ hasText: "Motion" });

  await selectDriveDirection(page, "forward");
  await expect(motion).toContainText("forward · creep");
  await selectDriveSpeed(page, "fast");
  await expect(motion).toContainText("forward · fast");
  await selectDriveDirection(page, "stop");
  await expect(motion).toContainText("stopped");
  await expect(
    page.getByRole("button", { name: "Fast speed" }),
  ).toHaveAttribute("aria-pressed", "true");

  await selectDriveDirection(page, "reverse");
  await expect(motion).toContainText("reverse · fast");
  await selectDriveSpeed(page, "creep");
  await expect(motion).toContainText("reverse · creep");
  await selectDriveDirection(page, "reverse");
  await expect(motion).toContainText("stopped");
});

test("guided mode marks the target steering position without the old grip box", async ({
  page,
}) => {
  const wheel = page.getByRole("slider", { name: "Steering wheel" });
  await expect(wheel).toHaveAttribute("data-guide-visible", "true");
  expect(
    Math.abs(
      Number(await wheel.getAttribute("data-guide-target-deg")),
    ),
  ).toBeLessThan(20);
  await expect(page.locator(".wheel-guide-marker")).toBeVisible();
  await expect(page.locator(".wheel-guide-readout")).toContainText(
    "Guide wheel centred",
  );
  await expect(page.locator(".grip-readout")).toHaveCount(0);

  await page.getByLabel("Training mode").selectOption("unassisted");
  await expect(wheel).toHaveAttribute("data-guide-visible", "false");
  await expect(page.locator(".wheel-guide-marker")).toHaveCount(0);
  await expect(page.locator(".wheel-guide-readout")).toHaveCount(0);
});

test("the steering panel shows the current road-wheel angle", async ({
  page,
}) => {
  const wheel = page.getByRole("slider", { name: "Steering wheel" });
  const roadWheels = page.getByRole("img", { name: /Road wheels/ });

  await expect(roadWheels).toHaveAttribute("data-direction", "straight");
  await wheel.focus();
  await page.keyboard.press("ArrowLeft");
  await page.keyboard.press("ArrowLeft");
  await expect(roadWheels).toHaveAttribute("data-direction", "left");
  await expect(roadWheels).toContainText("1.4° left");
  await expect(
    roadWheels.locator(".road-wheel-tire").first(),
  ).not.toHaveCSS("transform", "none");
});

test("stationary steering input does not move the guide target", async ({
  page,
}) => {
  test.setTimeout(90_000);
  await page.clock.install();
  await page.reload();
  await expect(page.locator(".app-shell")).toHaveAttribute(
    "data-ready",
    "true",
    { timeout: 20_000 },
  );
  const browserNow = await page.evaluate(() => Date.now());
  await page.clock.pauseAt(new Date(browserNow + 1_000));

  const wheel = page.getByRole("slider", { name: "Steering wheel" });
  const phase = page.locator(".simulator-status .eyebrow");
  const setWheelToGuide = async () => {
    const targetDeg = Number(
      await wheel.getAttribute("data-guide-target-deg"),
    );
    await wheel.evaluate((element, requestedDeg) => {
      element.dispatchEvent(
        new KeyboardEvent("keydown", {
          key: "Home",
          bubbles: true,
          cancelable: true,
        }),
      );
      const key = requestedDeg >= 0 ? "ArrowLeft" : "ArrowRight";
      const count = Math.round(Math.abs(requestedDeg) / 12);
      for (let step = 0; step < count; step += 1) {
        element.dispatchEvent(
          new KeyboardEvent("keydown", {
            key,
            bubbles: true,
            cancelable: true,
          }),
        );
      }
    }, targetDeg);
  };

  const initialTargetBeforeMotion = await wheel.getAttribute(
    "data-guide-target-deg",
  );
  await setWheelToGuide();
  await page.clock.runFor(240);
  await expect(wheel).toHaveAttribute(
    "data-guide-target-deg",
    initialTargetBeforeMotion ?? "",
  );
  await expect(page.locator(".app-shell")).toHaveAttribute(
    "data-guide-gear",
    "forward",
  );

  await selectDriveDirection(page, "forward");
  for (let step = 0; step < 500; step += 1) {
    if ((await phase.textContent()) === "Setup ready") break;
    await setWheelToGuide();
    await page.clock.runFor(240);
  }
  await selectDriveDirection(page, "stop");
  await expect(phase).toHaveText("Setup ready");

  const initialTarget = await wheel.getAttribute(
    "data-guide-target-deg",
  );
  await setWheelToGuide();
  await page.clock.runFor(240);
  await expect(wheel).toHaveAttribute(
    "data-guide-target-deg",
    initialTarget ?? "",
  );
});

test("watch guided demo completes through the same touch-drive control path", async ({
  page,
}, testInfo) => {
  test.setTimeout(120_000);
  test.skip(
    testInfo.project.name !== "laptop",
    "The complete demo needs one representative browser size.",
  );
  // Advance at the simulator's maximum accepted frame duration so the
  // end-to-end UI-path check remains fast without skipping any physics time.
  await installBatchedAnimationFrames(page, 80);
  await page.reload();
  await expect(page.locator(".app-shell")).toHaveAttribute(
    "data-ready",
    "true",
    { timeout: 20_000 },
  );
  await page.getByLabel("Campsite side").selectOption("passenger");
  await page.evaluate(() => {
    const demoWindow = window as typeof window & {
      __guidedDemoDriveSelections?: string[];
      __guidedDemoSawFast?: boolean;
      __guidedDemoWheelSamples?: number[];
    };
    demoWindow.__guidedDemoDriveSelections = [];
    demoWindow.__guidedDemoSawFast = false;
    demoWindow.__guidedDemoWheelSamples = [];
    const recordDriveState = () => {
      const direction = document
        .querySelector(".app-shell")
        ?.getAttribute("data-drive-direction");
      if (
        direction &&
        demoWindow.__guidedDemoDriveSelections?.at(-1) !==
          direction
      ) {
        demoWindow.__guidedDemoDriveSelections?.push(direction);
      }
      if (
        [...document.querySelectorAll(".telemetry-card")].some(
          (card) =>
            card.textContent?.includes("Motion") &&
            card.textContent.includes("fast"),
        )
      ) {
        demoWindow.__guidedDemoSawFast = true;
      }
      const wheelValue = Number(
        document
          .querySelector('[role="slider"][aria-label="Steering wheel"]')
          ?.getAttribute("aria-valuenow"),
      );
      if (
        Number.isFinite(wheelValue) &&
        demoWindow.__guidedDemoWheelSamples?.at(-1) !== wheelValue
      ) {
        demoWindow.__guidedDemoWheelSamples?.push(wheelValue);
      }
    };
    new MutationObserver(recordDriveState).observe(document.body, {
      attributes: true,
      childList: true,
      characterData: true,
      subtree: true,
    });
    recordDriveState();
  });

  const demoSpeed = page.getByLabel("Guided demo speed");
  await expect(demoSpeed).toHaveValue("fast");
  await demoSpeed.selectOption("creep");
  await expect(demoSpeed).toHaveValue("creep");
  await demoSpeed.selectOption("fast");
  await page
    .getByRole("button", { name: "Watch guided demo" })
    .click();
  await expect(demoSpeed).toHaveValue("fast");
  await expect(page.locator(".app-shell")).toHaveAttribute(
    "data-guided-demo-active",
    "true",
  );
  await expect(
    page.getByText("Live demo · fast", { exact: true }),
  ).toBeVisible();
  await expect(
    page.getByRole("slider", { name: "Steering wheel" }),
  ).toHaveAttribute("aria-disabled", "true");

  const phase = page.locator(".simulator-status .eyebrow");
  for (let step = 0; step < 360; step += 1) {
    if (
      (await page.locator(".incident-banner").count()) > 0 ||
      (await phase.textContent()) === "Placement ready"
    ) {
      break;
    }
    await page.waitForTimeout(250);
  }

  await expect(phase).toHaveText("Placement ready");
  const appShell = page.locator(".app-shell");
  expect(
    Number(await appShell.getAttribute("data-placement-error-m")),
  ).toBeLessThanOrEqual(0.25);
  const rearClearanceM = Number(
    await appShell.getAttribute("data-rear-clearance-m"),
  );
  expect(rearClearanceM).toBeGreaterThanOrEqual(0.5);
  expect(rearClearanceM).toBeLessThanOrEqual(1);
  await expect(appShell).toHaveAttribute(
    "data-trailer-envelope-inside-pad",
    "true",
  );
  await expect(
    page.locator(".simulator-status .status-copy"),
  ).toContainText("rear is at the target");
  await expect(
    page.locator(".simulator-status .status-copy"),
  ).not.toContainText("hold ↓");
  await expect(page.locator(".incident-banner")).toHaveCount(0);
  await expect(appShell).toHaveAttribute(
    "data-guided-demo-active",
    "false",
  );
  await expect(
    page.getByRole("button", { name: "Watch guided demo" }),
  ).toBeVisible();
  const demoDriveSelections = await page.evaluate(
    () =>
      (
        window as typeof window & {
          __guidedDemoDriveSelections?: string[];
        }
      ).__guidedDemoDriveSelections ?? [],
  );
  expect(demoDriveSelections).toContain("forward");
  expect(demoDriveSelections).toContain("reverse");
  const unnecessaryStops = demoDriveSelections.filter(
    (selection, index, selections) =>
      selection === "stopped" &&
      index > 0 &&
      index < selections.length - 1 &&
      selections[index - 1] === selections[index + 1],
  );
  expect(
    unnecessaryStops,
    `the demo should not stop merely to catch its steering target: ${demoDriveSelections.join(" → ")}`,
  ).toHaveLength(0);
  const wheelSamples = await page.evaluate(
    () =>
      (
        window as typeof window & {
          __guidedDemoWheelSamples?: number[];
        }
      ).__guidedDemoWheelSamples ?? [],
  );
  const materialSwingDeg = 12;
  let steeringDirection = 0;
  const initialWheelSample = wheelSamples[0] ?? 0;
  let steeringExtreme = initialWheelSample;
  let steeringReversals = 0;
  for (const wheelSample of wheelSamples.slice(1)) {
    if (steeringDirection === 0) {
      const initialDelta = wheelSample - initialWheelSample;
      if (Math.abs(initialDelta) >= materialSwingDeg) {
        steeringDirection = Math.sign(initialDelta);
        steeringExtreme = wheelSample;
      }
    } else if (steeringDirection > 0) {
      steeringExtreme = Math.max(steeringExtreme, wheelSample);
      if (steeringExtreme - wheelSample >= materialSwingDeg) {
        steeringReversals += 1;
        steeringDirection = -1;
        steeringExtreme = wheelSample;
      }
    } else {
      steeringExtreme = Math.min(steeringExtreme, wheelSample);
      if (wheelSample - steeringExtreme >= materialSwingDeg) {
        steeringReversals += 1;
        steeringDirection = 1;
        steeringExtreme = wheelSample;
      }
    }
  }
  expect(
    steeringReversals,
    `the demo should not hunt through repeated ${materialSwingDeg}° steering corrections: ${steeringReversals} reversals`,
  ).toBeLessThanOrEqual(12);
  await expect(
    page.getByRole("button", { name: "Stop driving" }),
  ).toHaveAttribute("aria-pressed", "true");
  expect(
    await page.evaluate(
      () =>
        (
          window as typeof window & {
            __guidedDemoSawFast?: boolean;
          }
        ).__guidedDemoSawFast,
    ),
  ).toBe(true);
});

test("guided demo steering changes smoothly at the configured physical rate", async ({
  page,
}, testInfo) => {
  test.skip(
    testInfo.project.name !== "laptop",
    "The steering trace needs one representative browser size.",
  );
  await page.clock.install();
  await page.reload();
  await expect(page.locator(".app-shell")).toHaveAttribute(
    "data-ready",
    "true",
    { timeout: 20_000 },
  );
  const browserNow = await page.evaluate(() => Date.now());
  await page.clock.pauseAt(new Date(browserNow + 1_000));
  await page
    .getByRole("button", { name: "Watch guided demo" })
    .click();

  const wheel = page.getByRole("slider", { name: "Steering wheel" });
  const samples: number[] = [];
  const guideSamples: number[] = [];
  for (let step = 0; step < 800; step += 1) {
    await page.clock.runFor(40);
    samples.push(Number(await wheel.getAttribute("aria-valuenow")));
    guideSamples.push(
      Number(await wheel.getAttribute("data-guide-target-deg")),
    );
    if (
      samples.length >= 20 &&
      Math.max(...samples) - Math.min(...samples) >= 48
    ) {
      break;
    }
  }

  expect(Math.max(...samples) - Math.min(...samples)).toBeGreaterThanOrEqual(
    48,
  );
  const largestFortyMillisecondStep = Math.max(
    ...samples.slice(1).map((value, index) =>
      Math.abs(value - samples[index]),
    ),
  );
  // At the default 0.25 turns/second, the wheel can physically move 3.6°
  // during a 40 ms sample. Allow rounding to the integer ARIA value.
  expect(largestFortyMillisecondStep).toBeLessThanOrEqual(5);
  const largestGuideStep = Math.max(
    ...guideSamples.slice(1).map((value, index) =>
      Math.abs(value - guideSamples[index]),
    ),
  );
  expect(largestGuideStep).toBeLessThanOrEqual(5);
});

test("fast guided demo completes in the embedded viewport without contact", async ({
  page,
}, testInfo) => {
  test.setTimeout(120_000);
  test.skip(
    testInfo.project.name !== "embedded-browser",
    "The production-sized maneuver needs the embedded browser project.",
  );
  // The in-app browser may present requestAnimationFrame at roughly 1 Hz
  // while Codex is controlling a backgrounded tab.
  await installBatchedAnimationFrames(page, 1_000);
  await page.setViewportSize({ width: 643, height: 890 });
  await page.reload();
  await expect(page.locator(".app-shell")).toHaveAttribute(
    "data-ready",
    "true",
    { timeout: 20_000 },
  );
  await page.getByLabel("Campsite side").selectOption("passenger");
  await expect(page.locator(".world-canvas")).toHaveAttribute(
    "aria-label",
    /passenger side campsite/i,
  );
  await page.evaluate(() => {
    const demoWindow = window as typeof window & {
      __guidedDemoSteeringKeyUps?: string[];
    };
    demoWindow.__guidedDemoSteeringKeyUps = [];
    window.addEventListener("keyup", (event) => {
      if (
        !event.isTrusted &&
        (event.code === "ArrowLeft" ||
          event.code === "ArrowRight")
      ) {
        demoWindow.__guidedDemoSteeringKeyUps?.push(event.code);
      }
    });
  });
  await page
    .getByRole("button", { name: "Watch guided demo" })
    .click();

  const appShell = page.locator(".app-shell");
  const phase = page.locator(".simulator-status .eyebrow");
  for (let step = 0; step < 360; step += 1) {
    if (
      (await page.locator(".incident-banner").count()) > 0 ||
      (await phase.textContent()) === "Placement ready"
    ) {
      break;
    }
    await page.waitForTimeout(250);
  }

  await expect(page.locator(".incident-banner")).toHaveCount(0);
  await expect(phase).toHaveText("Placement ready");
  await expect(appShell).toHaveAttribute(
    "data-trailer-envelope-inside-pad",
    "true",
  );
  const elapsedText = await page
    .getByLabel("Attempt status")
    .locator("span")
    .first()
    .textContent();
  const [minutes = 0, seconds = 0] = (elapsedText ?? "0:00")
    .split(":")
    .map(Number);
  expect(minutes * 60 + seconds).toBeLessThanOrEqual(75);
  expect(
    await page.evaluate(
      () =>
        (
          window as typeof window & {
            __guidedDemoSteeringKeyUps?: string[];
          }
        ).__guidedDemoSteeringKeyUps ?? [],
    ),
  ).toEqual(
    expect.arrayContaining(["ArrowLeft", "ArrowRight"]),
  );
});

test("the maximum guided steering rate is configurable", async ({ page }) => {
  await page.getByRole("button", { name: "Rig setup" }).click();
  const rate = page.getByLabel("Maximum guided steering rate");
  await expect(rate).toHaveValue("0.25");
  await rate.fill("0.3");
  await page.getByRole("button", { name: "Apply rig" }).click();

  await page.reload();
  await expect(page.locator(".app-shell")).toHaveAttribute(
    "data-ready",
    "true",
    { timeout: 20_000 },
  );
  await page.getByRole("button", { name: "Rig setup" }).click();
  await expect(
    page.getByLabel("Maximum guided steering rate"),
  ).toHaveValue("0.3");
});

test("the previous automatic steering rate migrates to the slower default", async ({
  page,
}) => {
  await page.evaluate(() => {
    const key = "backing-coach-settings-v1";
    const saved = JSON.parse(window.localStorage.getItem(key) ?? "{}");
    delete saved.settingsVersion;
    saved.maxSteeringWheelTurnsPerSecond = 0.5;
    window.localStorage.setItem(key, JSON.stringify(saved));
  });
  await page.reload();
  await expect(page.locator(".app-shell")).toHaveAttribute(
    "data-ready",
    "true",
    { timeout: 20_000 },
  );
  await page.getByRole("button", { name: "Rig setup" }).click();
  await expect(
    page.getByLabel("Maximum guided steering rate"),
  ).toHaveValue("0.25");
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

  await page
    .getByRole("button", { name: "Centre steering wheel" })
    .click();
  await expect(wheel).toHaveAttribute("aria-valuenow", "0");
});

test("one uninterrupted circular mouse drag reaches both multi-turn steering locks", async ({
  page,
}) => {
  const wheel = page.getByRole("slider", { name: "Steering wheel" });
  const box = await wheel.boundingBox();
  expect(box).not.toBeNull();
  if (!box) return;

  const centreX = box.x + box.width / 2;
  const centreY = box.y + box.height / 2;
  const radius = box.width * 0.38;
  for (const direction of [-1, 1]) {
    await wheel.press("Home");
    await page.mouse.move(centreX, centreY + radius);
    await page.mouse.down();
    for (let step = 1; step <= 54; step += 1) {
      const angle =
        Math.PI / 2 + direction * Math.PI * 3 * (step / 54);
      await page.mouse.move(
        centreX + Math.cos(angle) * radius,
        centreY + Math.sin(angle) * radius,
      );
    }
    await page.mouse.up();

    const rotationDeg = Number(
      await wheel.getAttribute("aria-valuenow"),
    );
    expect(
      rotationDeg * -direction,
      "one uninterrupted circular drag should reach the corresponding steering lock",
    ).toBeGreaterThan(500);
    await expect(page.locator(".wheel-turn-counter")).toContainText(
      "1.5×",
    );
    await expect(page.locator(".wheel-wrap-spiral")).toHaveAttribute(
      "data-turns",
      "1.5",
    );
    await expect(page.locator(".wheel-wrap-spiral")).toHaveAttribute(
      "data-direction",
      direction > 0 ? "right" : "left",
    );
    await expect(page.locator(".wheel-wrap-spiral")).toHaveAttribute(
      "data-wrap",
      "second",
    );
  }
});

test("a guided recovery can move away from contact without reopening the incident", async ({
  page,
}, testInfo) => {
  test.setTimeout(120_000);
  test.skip(
    testInfo.project.name !== "laptop",
    "The recovery reproduction needs one representative browser size.",
  );

  await page.clock.install();
  await page.reload();
  await expect(page.locator(".app-shell")).toHaveAttribute(
    "data-ready",
    "true",
  );
  const browserNow = await page.evaluate(() => Date.now());
  await page.clock.pauseAt(new Date(browserNow + 1_000));
  await expandDrivingDetails(page);

  const wheel = page.getByRole("slider", { name: "Steering wheel" });
  const phase = page.locator(".simulator-status .eyebrow");
  const cue = page.locator(".simulator-status .status-copy");
  const setWheelTo = async (targetDeg: number) => {
    await wheel.evaluate((element, requestedDeg) => {
      element.dispatchEvent(
        new KeyboardEvent("keydown", {
          key: "Home",
          bubbles: true,
          cancelable: true,
        }),
      );
      const key = requestedDeg >= 0 ? "ArrowLeft" : "ArrowRight";
      const count = Math.round(Math.abs(requestedDeg) / 12);
      for (let index = 0; index < count; index += 1) {
        element.dispatchEvent(
          new KeyboardEvent("keydown", {
            key,
            bubbles: true,
            cancelable: true,
          }),
        );
      }
    }, targetDeg);
  };
  const followGuideForStep = async (durationMs = 120) => {
    await setWheelTo(
      Number(await wheel.getAttribute("data-guide-target-deg")),
    );
    await page.clock.runFor(durationMs);
  };

  await page.getByLabel("Campsite side").selectOption("driver");
  await page.getByLabel("Training mode").selectOption("unassisted");
  await page.getByLabel("Training mode").selectOption("guided");

  await selectDriveDirection(page, "forward");
  for (let step = 0; step < 500; step += 1) {
    if ((await phase.textContent()) === "Setup ready") break;
    await followGuideForStep(240);
  }
  await selectDriveDirection(page, "stop");
  await expect(phase).toHaveText("Setup ready");
  await setWheelTo(
    Number(await wheel.getAttribute("data-guide-target-deg")),
  );
  await expect(cue).toContainText("Tap Reverse");

  await selectDriveDirection(page, "reverse");
  for (let step = 0; step < 145; step += 1) {
    await followGuideForStep();
  }
  const currentTarget = Number(
    await wheel.getAttribute("data-guide-target-deg"),
  );
  await setWheelTo(currentTarget >= 0 ? -544 : 544);
  for (let step = 0; step < 180; step += 1) {
    if ((await page.locator(".incident-banner").count()) > 0) break;
    await page.clock.runFor(120);
  }
  await expect(page.locator(".incident-banner")).toBeVisible();
  await expect(page.locator(".app-shell")).toHaveAttribute(
    "data-drive-direction",
    "stopped",
  );
  const hitchAngleText = await page
    .getByRole("region", { name: "Live telemetry" })
    .locator(".telemetry-card")
    .filter({ hasText: "Hitch angle" })
    .locator("strong")
    .textContent();
  expect(
    Number(hitchAngleText?.replace("°", "")),
    "the reproduction should reach the same caution-angle contact class",
  ).toBeGreaterThanOrEqual(45);

  await page
    .locator(".incident-banner")
    .getByRole("button", { name: "Guide a recovery" })
    .click();
  await expect(phase).toHaveText("Guided recovery");
  await expect(page.locator(".incident-banner")).toHaveCount(0);
  await expect(page.locator(".canvas-legend")).toContainText(
    "Recovery route",
  );
  await expect(page.locator(".canvas-legend")).not.toContainText(
    "Rear prediction",
  );

  let selectedDirection: "forward" | "reverse" | "stop" = "stop";
  let previousCue = "";
  for (let step = 0; step < 600; step += 1) {
    if ((await phase.textContent()) !== "Guided recovery") break;
    const cueText = (await cue.textContent()) ?? "";
    const requestedDirection = cueText.includes("tap Forward")
      ? "forward"
      : cueText.includes("tap Reverse")
        ? "reverse"
        : "stop";
    if (cueText !== previousCue) {
      if (selectedDirection !== "stop") {
        await selectDriveDirection(page, "stop");
      }
      selectedDirection = "stop";
      await setWheelTo(
        Number(await wheel.getAttribute("data-guide-target-deg")),
      );
      previousCue = cueText;
    }
    if (requestedDirection !== selectedDirection) {
      await selectDriveDirection(page, requestedDirection);
      selectedDirection = requestedDirection;
    }
    await followGuideForStep();
    expect(
      await page.locator(".incident-banner").count(),
      `contact reopened while following recovery cue: ${cueText}`,
    ).toBe(0);
  }
  if (selectedDirection !== "stop") {
    await selectDriveDirection(page, "stop");
  }

  await expect(phase).not.toHaveText("Guided recovery");
  await expect(page.locator(".incident-banner")).toHaveCount(0);
});

test("the live coaching cues complete the canonical back-in without contact", async ({
  page,
}, testInfo) => {
  test.setTimeout(240_000);
  test.skip(
    testInfo.project.name !== "laptop",
    "The full maneuver needs one representative browser size.",
  );

  await page.clock.install();
  await page.reload();
  await expect(page.locator(".app-shell")).toHaveAttribute(
    "data-ready",
    "true",
    { timeout: 20_000 },
  );
  await expect(page.getByLabel("Difficulty")).toHaveValue("learn");
  const browserNow = await page.evaluate(() => Date.now());
  await page.clock.pauseAt(new Date(browserNow + 1_000));

  const wheel = page.getByRole("slider", { name: "Steering wheel" });
  const cue = page.locator(".simulator-status .status-copy");
  const phase = page.locator(".simulator-status .eyebrow");
  const setWheelTo = async (targetDeg: number) => {
    await wheel.evaluate((element, requestedDeg) => {
      element.dispatchEvent(
        new KeyboardEvent("keydown", {
          key: "Home",
          bubbles: true,
          cancelable: true,
        }),
      );
      const key = requestedDeg >= 0 ? "ArrowLeft" : "ArrowRight";
      const count = Math.round(Math.abs(requestedDeg) / 12);
      for (let index = 0; index < count; index += 1) {
        element.dispatchEvent(
          new KeyboardEvent("keydown", {
            key,
            bubbles: true,
            cancelable: true,
          }),
        );
      }
    }, targetDeg);
  };
  await selectDriveDirection(page, "forward");
  for (let step = 0; step < 500; step += 1) {
    if ((await phase.textContent()) === "Setup ready") break;
    await setWheelTo(
      Number(await wheel.getAttribute("data-guide-target-deg")),
    );
    await page.clock.runFor(240);
  }
  await selectDriveDirection(page, "stop");
  await expect(phase).toHaveText("Setup ready");
  await setWheelTo(
    Number(await wheel.getAttribute("data-guide-target-deg")),
  );
  await expect(cue).toContainText("Tap Reverse");

  let selectedDirection: "forward" | "reverse" | "stop" = "stop";
  for (let step = 0; step < 900; step += 1) {
    const phaseText = await phase.textContent();
    if (
      phaseText === "Stop here" ||
      phaseText === "Placement ready"
    ) {
      break;
    }

    const cueText = (await cue.textContent()) ?? "";
    await setWheelTo(
      Number(await wheel.getAttribute("data-guide-target-deg")),
    );
    const guideGear = await wheel.getAttribute("data-guide-gear");
    const requestedDirection: "forward" | "reverse" | "stop" =
      guideGear === "forward"
        ? "forward"
        : guideGear === "reverse"
          ? "reverse"
          : "stop";
    if (requestedDirection !== selectedDirection) {
      await selectDriveDirection(page, requestedDirection);
      selectedDirection = requestedDirection;
    }
    await page.clock.runFor(240);
    expect(
      await page.locator(".incident-banner").count(),
      `unexpected incident while following cue: ${cueText}`,
    ).toBe(0);
  }
  if (selectedDirection !== "stop") {
    await selectDriveDirection(page, "stop");
  }

  await expect(phase).toHaveText("Placement ready");
  await expect(page.locator(".incident-banner")).toHaveCount(0);
  await expect(
    page.getByRole("button", {
      name: "Trailer aligned · Finish attempt",
    }),
  ).toBeVisible();
});
