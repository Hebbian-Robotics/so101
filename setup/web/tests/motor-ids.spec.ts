import { expect, test } from "@playwright/test";

const motors = [
  "shoulder_pan",
  "shoulder_lift",
  "elbow_flex",
  "wrist_flex",
  "wrist_roll",
  "gripper",
].map((joint, index) => ({ id: index + 1, joint }));

function options(
  ports = [{ port: "/dev/ttyUSB-test", description: "Test adapter" }],
) {
  return { motors, ports };
}

test("batch programming requires isolation, verifies each motor, and advances or skips", async ({
  page,
}) => {
  const posts: unknown[] = [];
  await page.route("**/api/motor-ids", async (route) => {
    if (route.request().method() === "GET") {
      await route.fulfill({
        json: options([
          { port: "/dev/ttyUSB-other", description: "Other adapter" },
          { port: "/dev/ttyUSB-test", description: "Test adapter" },
        ]),
      });
      return;
    }
    const request = route.request().postDataJSON();
    posts.push(request);
    await route.fulfill({ json: { motor_id: request.motor_id } });
  });

  await page.goto("/motor-ids");
  const programFirst = page.getByRole("button", { name: "Program ID 1" });
  await expect(programFirst).toBeVisible();
  await expect(programFirst).toBeDisabled();

  await page.getByLabel("USB servo adapter").selectOption("/dev/ttyUSB-test");
  const isolation = page.getByRole("checkbox", {
    name: "Only this loose motor is connected",
  });
  await isolation.click();
  await expect(programFirst).toBeEnabled();
  await isolation.click();
  await expect(programFirst).toBeDisabled();
  await isolation.click();
  await expect(programFirst).toBeEnabled();
  await programFirst.click();
  await expect(page.getByText("Verified: Shoulder pan (ID 1)")).toBeVisible();
  expect(posts).toEqual([
    {
      port: "/dev/ttyUSB-test",
      motor_id: 1,
      isolated_motor: true,
    },
  ]);

  await page.getByRole("button", { name: "Next motor" }).click();
  await expect(
    page.getByRole("heading", { name: "Shoulder lift (ID 2)" }),
  ).toBeVisible();
  await page.getByRole("button", { name: "Skip Shoulder lift (ID 2)" }).click();
  await expect(
    page.getByRole("heading", { name: "Elbow flex (ID 3)" }),
  ).toBeVisible();
  await expect(page.getByText("Skipped")).toBeVisible();
});

test("single programming reports a mismatched servo reply and can retry", async ({
  page,
}) => {
  const posts: unknown[] = [];
  let replies = 0;
  await page.route("**/api/motor-ids", async (route) => {
    if (route.request().method() === "GET") {
      await route.fulfill({ json: options() });
      return;
    }
    const request = route.request().postDataJSON();
    posts.push(request);
    replies += 1;
    await route.fulfill({ json: { motor_id: replies === 1 ? 3 : 4 } });
  });

  await page.goto("/motor-ids");
  await page.getByRole("radio", { name: "Program one ID" }).click();
  await page.getByLabel("Follower joint").selectOption("4");
  await page
    .getByRole("checkbox", {
      name: "Only this loose motor is connected",
    })
    .click();
  const program = page.getByRole("button", { name: "Program ID 4" });
  await program.click();
  await expect(page.getByText("Unexpected motor ID returned.")).toBeVisible();
  await expect(page.getByText("Verified:")).toHaveCount(0);

  await page
    .getByRole("checkbox", {
      name: "Only this loose motor is connected",
    })
    .click();
  await program.click();
  await expect(page.getByText("Verified: Wrist flex (ID 4)")).toBeVisible();
  expect(posts).toHaveLength(2);
  expect(posts[1]).toEqual({
    port: "/dev/ttyUSB-test",
    motor_id: 4,
    isolated_motor: true,
  });
});
