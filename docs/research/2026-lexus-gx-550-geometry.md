# 2026 Lexus GX 550 geometry for Backing Coach

## Recommendation

Use the regular-body GX 550 dimensions below for the default rig. They apply to
Premium, Premium+, Luxury, and Luxury+ grades. If the simulator later exposes
the Overtrail body as a separate choice, only the body width needs to change for
the plan-view geometry used today.

| Simulator field | Recommended value | Basis |
| --- | ---: | --- |
| `wheelbaseM` | `2.84988` | Official 112.20 in wheelbase |
| `rearAxleToFrontBumperM` | `3.81000` | Official wheelbase + front overhang: 112.20 + 37.80 = 150.00 in |
| `rearAxleToRearBumperM` | `1.19507` | Official 47.05 in rear overhang |
| `rearAxleToHitchM` | `1.31318` | Official 51.7 in weight-carrying ball position, measured from the rear-axle centerline |
| `bodyWidthM` | `1.97993` | Official 77.95 in width for Premium/Luxury grades |
| `steeringRatio` | `17.65` (estimated) | Bicycle-model calibration from official turning geometry and 3.2 lock-to-lock turns |
| `maxRoadWheelAngleDeg` | `32.63` (estimated) | Bicycle-model calibration from official turning geometry |

The exact unrounded source dimensions should remain the canonical values; the
metric values above are direct conversions using 1 in = 0.0254 m.

## Official dimensions

Lexus's 2026 GX specification sheet lists the following dimensions:

| Dimension | Premium (+) / Luxury (+) | Overtrail (+) |
| --- | ---: | ---: |
| Overall length | 197.05 in (5.00507 m) | 197.05 in (5.00507 m) |
| Wheelbase | 112.20 in (2.84988 m) | 112.20 in (2.84988 m) |
| Overall width, excluding mirrors | 77.95 in (1.97993 m) | 78.74 in (2.00000 m) |
| Front overhang | 37.80 in (0.96012 m) | 37.80 in (0.96012 m) |
| Rear overhang | 47.05 in (1.19507 m) | 47.05 in (1.19507 m) |
| Front tread | 65.63 in (1.66700 m) | 66.42 in (1.68707 m) |
| Rear tread | 65.67 in (1.66802 m) | 66.46 in (1.68808 m) |

The dimensions are internally consistent:

`37.80 in front overhang + 112.20 in wheelbase + 47.05 in rear overhang = 197.05 in overall length`.

The 2025 consumer brochure quotes 83.22 in **with mirrors**. That value should
not be used for the current collision body polygon; 77.95 in is the official
body width for the non-Overtrail GX. Mirror envelopes can be modeled separately
if the simulator gains mirror collisions.

Sources:

- [Lexus USA Newsroom: 2026 Lexus GX](https://pressroom.lexus.com/vehicle/2026-lexus-gx/) — Lexus says the 2026 GX carries over from the prior model year and links the official product specification sheet.
- [Official 2026 GX specification sheet (PDF)](https://lexus-cms-media.s3.us-east-2.amazonaws.com/wp-content/uploads/2025/10/2026-GX-Spec-Sheet-FINAL.pdf?download=1), pp. 1–4 — dimensions, overhangs, tread, steering turns, turning radius, tow hitch, and towing capacities.
- [Official 2025 Lexus GX brochure (PDF)](https://www.lexus.com/content/dam/lexus/documents/brochures/models/2025/MY25-Lexus-GX-Brochure.pdf), p. 21 — 83.22 in width including mirrors and the same 197.04/112.2 in consumer-rounded length/wheelbase figures.

## Hitch geometry

The 2026 GX owner's manual supplies the measurement the kinematic model needs,
instead of requiring an image-based hitch estimate:

- Weight-carrying ball position: **51.7 in (1312.2 mm)** behind the rear-axle
  centerline.
- Hitch receiver pin-hole position: **44.9 in (1140.2 mm)** behind the rear-axle
  centerline.
- Lexus lists the tow hitch as standard on every 2026 grade.

The official rear body overhang is 47.05 in, so the specified ball center is
4.65 in (118.11 mm) behind the nominal rear bumper plane. Use the ball position
directly for `rearAxleToHitchM`; do not add another receiver or bumper allowance.

Source:

- [Official 2026 Lexus GX 550 owner's manual (PDF)](https://assets.sia.toyota.com/publications/en/om-s/OM60U55U/pdf/OM60U55U.pdf), printed p. 189 — diagram explicitly measures both the ball and receiver pin-hole positions from the rear-axle centerline.

## Steering calibration

The official 2026 specification sheet gives:

- Steering travel: **3.2 turns lock-to-lock**, or approximately 1.6 turns /
  576 degrees from center to either lock if the rack is symmetric.
- Minimum turning radius at the tire: **19.7 ft**.
- Minimum turning radius at the body: **21.0 ft**.

Lexus does not publish either a fixed steering ratio or a single road-wheel
angle. Both simulator steering values therefore remain estimates. A
plan-view/bicycle-model calibration can use the official 19.7 ft outer-tire
radius, 112.2 in wheelbase, and 65.63 in front tread:

1. Approximate the rear-axle-center turning radius as
   `sqrt(236.4² - 112.2²) - 65.63/2 = 175.26 in`.
2. Compute the equivalent bicycle road-wheel angle:
   `atan(112.2 / 175.26) = 32.63°`.
3. Divide the 576° steering-wheel travel per side by 32.63°:
   `steeringRatio = 17.65`.

This is an inference for the simulator, not a Lexus-published steering ratio.
It neglects Ackermann differences between the inside and outside front wheels
and variable steering-system behavior. It is nevertheless grounded in Lexus's
published turning circle and is close to the simulator's existing 17:1 / 32°
approximation.

## Towing context

All 2026 GX grades have a standard tow hitch. Official maximum capacities vary
by trim and, for some grades, seating configuration:

- Premium: 9,063 lb
- Premium+: 9,041–9,063 lb
- Luxury: 7,844–8,020 lb
- Luxury+: 7,601–7,800 lb
- Overtrail: 9,096 lb
- Overtrail+: 9,063 lb

These ratings establish that the vehicle is intended for conventional trailer
towing, but they do not change low-speed kinematic geometry. The simulator
should use the exact 51.7 in ball position regardless of grade.
