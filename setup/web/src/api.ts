import { z } from "zod";

export const apiErrorSchema = z.object({ message: z.string() });

export async function requestJointAdjustment(
  index: number,
  deltaRadians: number,
): Promise<unknown> {
  if (!Number.isFinite(deltaRadians)) {
    throw new Error("Use a finite alignment adjustment.");
  }
  // The setup service accepts at most 0.1 radians per request.
  const stepCount = Math.max(1, Math.ceil(Math.abs(deltaRadians) / 0.1));
  const stepRadians = deltaRadians / stepCount;
  let result: unknown;
  for (let step = 0; step < stepCount; step += 1) {
    try {
      result = await requestJson("/api/action", {
        action: "adjust_joint",
        index,
        delta_radians: stepRadians,
      });
    } catch (error) {
      const message = error instanceof Error ? error.message : String(error);
      if (step === 0) throw error;
      const appliedDegrees = (step * stepRadians * 180) / Math.PI;
      throw new Error(
        `Adjustment interrupted after ${appliedDegrees.toFixed(1)} degrees. Check the model before adjusting again. ${message}`,
      );
    }
  }
  return result;
}

export async function requestJson(
  path: string,
  body?: object,
): Promise<unknown> {
  const response = await fetch(
    path,
    body && {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(body),
    },
  );
  const payload: unknown = await response.json();
  if (!response.ok) {
    const error = apiErrorSchema.safeParse(payload);
    throw new Error(
      error.success
        ? error.data.message
        : `Request failed (${response.status}).`,
    );
  }
  return payload;
}
