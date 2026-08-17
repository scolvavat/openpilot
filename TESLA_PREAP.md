# Tesla Model S Pre-AP Port

This branch adds experimental lateral steering support for a North American
2014 Tesla Model S built before Autopilot hardware. It has been road-tested on
one vehicle with a comma 3X. It is not a general compatibility claim for every
pre-AP Model S, model year, region, harness, or CAN layout.

This is custom, unofficial software. The driver must remain attentive and be
ready to steer and brake at all times. Validate each installation at very low
speed in a controlled, private area before using it anywhere else.

## Supported Configuration

- 2014 Tesla Model S, North American pre-AP configuration
- comma 3X
- No Autopilot ECU
- No radar required
- No comma pedal required
- Lateral steering only; longitudinal speed control remains the stock
  non-adaptive cruise system

The included fingerprint is the fingerprint observed on the validated car. A
different pre-AP car may need a separate fingerprint and CAN validation. Do not
force this fingerprint onto a vehicle whose observed messages differ.

## Driver Controls

| Input | Result |
| --- | --- |
| Pull the cruise stalk once | Engage openpilot lateral steering and send a stock cruise cancel |
| Pull the cruise stalk twice within 0.75 seconds | Engage openpilot lateral steering and stock non-adaptive cruise |
| Press the brake while engaged | Cancel stock cruise while retaining lateral authorization |
| Push the cruise stalk away | Disengage openpilot lateral steering and cancel stock cruise |

The brake blocks a new engagement. Always On Lateral is disabled for this
fingerprint so selecting Drive cannot engage steering by itself.

Openpilot still disengages or rejects steering when required by safety state,
including leaving Drive, opening a door, strong driver steering override,
EPAS rejection or inactivity, and detected system faults. These exits are not
optional and must not be bypassed.

## Installation

On a comma device setup screen, choose custom software and enter:

```text
installer.comma.ai/scolvavat/FrogPilot-Tesla-PreAP
```

That URL installs the `FrogPilot-Tesla-PreAP` branch from the public
`scolvavat/openpilot` repository. Installation requires internet access. A
clean install is recommended when moving from another openpilot or FrogPilot
branch.

The repository includes the signed Panda firmware built for this port. Do not
mix its Tesla source files with Panda firmware from another build.

Tailscale identity, vehicle parameters, calibration, SSH keys, and other device
state are intentionally not included. Each owner must configure their own
device and Tailscale connection.

## Network and Privacy Changes

This branch disables communication with comma infrastructure, including comma
registration/API access, Athena, uploader, updater, statsd, Sentry, and
tombstone uploads. It also disables FrogPilot telemetry and automatic online
update/model checks. FrogPilot's local web UI remains enabled.

The device is not fully air-gapped. Tailscale remains available, and traffic to
other providers can still occur when their features are configured or used,
such as maps, GitHub installation, GNSS assistance, or optional asset downloads.

## Validation Checklist

1. Confirm the vehicle is a pre-AP Model S and inspect its CAN fingerprint.
2. With the vehicle in Park, confirm openpilot reports the expected Tesla port
   and no radar or comma pedal requirement.
3. In Drive with the brake held, verify that steering cannot newly engage.
4. At very low speed in a controlled private area, verify pull-once, pull-twice,
   brake, and push-away behavior individually.
5. Verify push-away immediately removes lateral steering authority every time.
6. Verify door, gear, driver override, EPAS, and fault disengagement behavior.
7. Stop testing immediately if controls mismatch, CAN, camera, process lag,
   steering, or communication alerts appear.

## Tests Performed

- 15 Tesla pre-AP Python engagement and isolation tests
- 15 Panda Tesla pre-AP safety tests
- Clean H7 Panda firmware build and flash
- Stationary checks and controlled low-speed testing on the validated vehicle

Passing these tests does not establish compatibility with another vehicle.

## Upstream Projects

This work is based on FrogPilot and comma.ai openpilot. Their original notices
and attribution remain in the repository. See `LICENSE` for the MIT license.
