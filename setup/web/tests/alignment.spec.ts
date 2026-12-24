import { expect, test } from "@playwright/test";

function review(positionRadians: number | number[] = 0) {
  const positions = Array.isArray(positionRadians)
    ? positionRadians
    : Array(6).fill(positionRadians);
  return {
    model_variant: "soft-gripper-camera",
    stage: "review",
    controllers: [],
    serial: "test-arm",
    joints: [
      "shoulder_pan",
      "shoulder_lift",
      "elbow_flex",
      "wrist_flex",
      "wrist_roll",
      "gripper",
    ].map((name, index) => ({
      name,
      position_radians: positions[index],
      range_min: 500,
      range_max: 3500,
      sign: 1,
    })),
    can_recalibrate_joint: false,
    recalibrating_joint: null,
    review_revision: 1,
    home_joints_radians: [0, 0, 0, 0, 0],
    home_gripper_radians: 0,
    message: "",
  };
}

for (const refresh of ["success", "unavailable", "invalid"] as const) {
  test(`interrupted adjustment waits for current readings: ${refresh}`, async ({
    page,
  }) => {
    // Only the first stream sends a reading automatically. Reconnected streams
    // remain silent until the test explicitly delivers a fresh server sample.
    await page.addInitScript((initialView) => {
      class TestEventSource extends EventTarget {
        static streams: TestEventSource[] = [];
        onerror: (() => void) | null = null;
        constructor() {
          super();
          TestEventSource.streams.push(this);
          if (TestEventSource.streams.length === 1) {
            queueMicrotask(() => this.deliver(initialView));
          }
        }
        close() {}
        deliver(view: unknown) {
          this.dispatchEvent(
            new MessageEvent("view", { data: JSON.stringify(view) }),
          );
        }
      }
      Object.assign(window, { EventSource: TestEventSource });
    }, review());

    let chunks = 0;
    const positions = Array(6).fill(0);
    await page.route("**/api/action", async (route) => {
      const action = route.request().postDataJSON();
      chunks += 1;
      expect(action).toMatchObject({ action: "adjust_joint", index: 0 });
      expect(Math.abs(action.delta_radians)).toBeLessThanOrEqual(0.1 + 1e-12);
      positions[action.index] += action.delta_radians;
      if (chunks === 2) {
        // The second request applied, but its response was lost. Replaying the
        // first successful payload would still leave the display out of date.
        await route.abort();
      } else {
        await route.fulfill({ json: review(positions) });
      }
    });

    let refreshRequested = false;
    let releaseRefresh: () => void = () => {};
    const refreshGate = new Promise<void>((resolve) => {
      releaseRefresh = resolve;
    });
    await page.route("**/api/state", async (route) => {
      refreshRequested = true;
      await refreshGate;
      if (refresh === "unavailable") await route.abort();
      else {
        await route.fulfill({
          json: refresh === "success" ? review(positions) : {},
        });
      }
    });

    await page.goto("/");
    await page
      .getByRole("combobox", { name: "Alignment step size" })
      .selectOption("10");
    const increase = page.getByRole("button", {
      name: "Adjust Shoulder pan 10 degrees",
      exact: true,
    });
    const angle = page
      .getByRole("row")
      .filter({ hasText: "Shoulder pan" })
      .getByRole("cell")
      .first();
    await expect(angle).toHaveText("0.0°");
    await increase.click();
    await expect.poll(() => refreshRequested).toBe(true);
    expect(chunks).toBe(2);
    await expect(increase).toBeDisabled();
    await expect(
      page.getByRole("button", { name: "Reverse Shoulder pan", exact: true }),
    ).toBeDisabled();
    await expect(angle).toHaveText("0.0°");
    releaseRefresh();

    if (refresh !== "success") {
      await expect(
        page.getByText(/Waiting for current model readings/),
      ).toBeVisible();
      await expect(increase).toBeDisabled();
      await expect(angle).toHaveText("0.0°");
      expect(chunks).toBe(2);
      await page.evaluate((currentView) => {
        const source = window.EventSource as unknown as {
          streams: { deliver(view: unknown): void }[];
        };
        source.streams.at(-1)?.deliver(currentView);
      }, review(positions));
    }

    await expect(angle).toHaveText("10.0°");
    await expect(increase).toBeEnabled();
    await increase.click();
    await expect.poll(() => chunks).toBe(4);
    await expect(angle).toHaveText("20.0°");
  });
}
