# AGENTS.md

## Repository Role

- `researchanddesire/OSSM` is the canonical OSSM repository: software in
  `software/` (the PlatformIO firmware project in `software/firmware/`,
  tooling in `software/scripts/`, local development services in
  `software/dev/`), hardware in `hardware/`, and assembly documentation in
  `assembly-docs/`. It is the only source of official OSSM firmware releases,
  including dashboard updates and the documentation web flasher.
- `KinkyMakers/OSSM-hardware` is the community repository. Do not publish
  releases, add workflows, or enable Actions or GitHub Pages there. Bring
  community firmware changes in by merging its `main` into a branch started
  from `origin/staging`, keeping this repository's hardware and documentation
  layout (its `Software/` maps to `software/firmware/`); do not import its
  historical CAD, `Printed Parts`, or `Documentation` trees.
- Do not use GitHub Pages for any OSSM site, firmware, or documentation.

## Branch and Release Policy

These rules are the same in every R+D repository (rad-app, OSSM, LKBX, DTT, RADR and RadBLE) and apply to everyone who changes this one, people and coding agents alike. The repository's own details follow them.

### What `main` and `staging` mean

- **`main` is production.** What is on `main` is what customers get: the live dashboard, the published documentation and the firmware release line. Treat every merge into `main` as a release. Firmware has one more manual step after `main`; see "Firmware releases after `main`" below.
- **`staging` is release-candidate work.** It holds finished, reviewed work that is waiting to go to production. `staging` is promoted to `main` as a whole, in one same-repository `staging` → `main` pull request, so everything merged into `staging` reaches production at the next promotion. Nothing is left out at promotion time: keep `staging` ready to ship.

### Which pull request your work needs

1. **A hotfix opens a pull request into `main`.** A hotfix is an urgent fix for a problem in production. Branch from `origin/main`, keep the change to the fix itself, and open a ready-for-review pull request into `main`. After it merges, `main` is carried back into `staging`.
2. **A feature opens a pull request into `staging`.** Features, improvements, non-urgent repairs, refactors and tooling are feature work. Branch from `origin/staging` and open a ready-for-review pull request into `staging` once the work is complete, tested and meant to ship. It is checked and tested before it is merged into `staging`. `staging` is merged into `main` when a release is due; do not open or merge a `staging` → `main` promotion unless AJ asks for one.
3. **Experimental or unfinished work opens a draft pull request into `staging`.** Prototypes, concepts, spikes, hardware concepts, work that still needs design or testing, and anything nobody has agreed to ship stay in a **draft** pull request into `staging`. A draft is never merged. Mark it ready for review only when the work is finished and meant to ship; from then on it is feature work. If you are not sure whether work is ready, leave it as a draft.

Never merge a draft, and never merge experimental work into `staging` just to keep it somewhere: the next promotion takes it to production. A promotion has already carried experimental work into `main` this way.

### Firmware releases after `main`

A firmware merge into `main` does not reach customer devices by itself. It allocates the next version, then builds, signs and publishes an immutable `validating` candidate. Once the candidate passes validation it becomes the latest build, on the Internal channel that only R+D devices follow. A person then checks it and promotes it by hand on the admin firmware page: Alpha (early testers), then Beta (wider testing), then Production (all customers). Never skip, automate or work around that step.

### In this repository

- Persistent branches are lowercase `staging` and `main`. Fetch before branching.
- The firmware directory is `software/firmware/`. `FIRMWARE_PATHS` in `pr-firmware.yml` and `pr-target-policy.yml` and the `publish_firmware.yml` push paths define it; keep them in sync.
- Firmware feature work enters `staging` first: branch from `origin/staging` and open the PR into `staging`. Promote with a same-repository `staging` → `main` PR.
- A firmware hotfix goes to `main` directly from a `fix/<issue>` branch (an owner prefix such as `AJ/fix/<issue>` also works) started from `origin/main`. `PR target policy` refuses firmware changes into `main` from any other branch except the `staging` promotion, and counts both only from branches of this repository, never from a fork.
- `PR target policy` lets changes outside the firmware directory (documentation, hardware, BOMs, workflows) into either branch, and they need no build or hardware checks. The check does not choose the target for you; the rules above do. Documentation and BOM corrections for what already ships go to `main`, because the documentation site publishes from `main` only (see "Documentation Sync" below); documentation for work that has not reached `main` waits until it has. A workflow or tool that is broken on `main` gets a hotfix. New hardware, workflow and tooling work is feature work for `staging`, and hardware concepts are experimental: keep them as drafts.
- Drafts are validated like ready pull requests: `pr-firmware.yml` runs when a pull request opens and on every push, not when it is marked ready. Each push to a firmware draft takes a turn on the shared Test Rig, so push a draft when you want it validated.
- On every push to `main` and once a day, `hotfix-sync.yml` merges `main` back into `staging` directly as `rad-version-control[bot]` (main wins documentation and the firmware version). It opens a non-draft `main` → `staging` PR only when staging changed the same code.
- Firmware versions are allocated only for merges into `main`: `publish_firmware.yml` runs `.github/scripts/allocate_version.sh` (identical in every firmware repository), commits `AUTO: Version bump main <version>` to `Version.h` and `version.json` as `rad-version-control[bot]`, then builds, signs and publishes the candidate. Staging merges allocate nothing. Never hand-edit the version.
- `rad-version-control[bot]` bypasses every branch ruleset so version bumps and syncs push directly.
- Squash feature and fix PRs into one focused commit with a concise, imperative title. Merge `staging` → `main` promotions and `main` → `staging` sync PRs with a merge commit; never squash or rebase them.
- Use matching branch names and linked pull requests for changes spanning RAD App or another firmware repository.
- Staging firmware reports the `staging` track and checks `https://staging.researchanddesire.com`. Main firmware reports `main` and checks `https://dashboard.researchanddesire.com`.
- Firmware is update-eligible only after its immutable Supabase artifacts and all required validation records verify. Missing hardware runners leave a release in `validating`; never bypass a gate.

## Firmware Releases

- `publish_firmware.yml` runs after a firmware merge into `main`, and only
  from `main`. It allocates the next version through the dashboard, builds
  and tests the firmware, and publishes immutable `validating` releases: V2
  (16 MB) and V1 (4 MB), both from the current source: V2 from the
  `production` profile and V1 from `production-4mb`, which must fit the 4 MB
  OTA slot and keep Bluetooth. `finalize_release.yml` tags a production
  release only after its persisted gates pass.
- Releases reach Supabase only through the dashboard firmware API. Do not add
  GitHub Pages, S3, release-asset, or storage-alias publishing, and do not
  publish or attach release artifacts by hand.
- `FIRMWARE_PUBLISH_TOKEN` and `FIRMWARE_PROVENANCE_SIGNING_KEY_PEM` exist only
  as secrets of the `firmware-staging` (branch `staging`) and
  `firmware-production` (branch `main`) environments. `publish_firmware.yml`
  and `finalize_release.yml` deploy only `firmware-production`, which also
  holds `RAD_VERSION_CONTROL_PRIVATE_KEY` for the version bump; no workflow
  here deploys `firmware-staging`. `version-control` (branch `main`) holds
  `RAD_VERSION_CONTROL_PRIVATE_KEY` for `hotfix-sync.yml` and
  `trigger-assembly-docs.yml`, with `deployment: false` so it records no
  deployments. A job that reads the App key runs only from `main`, declares
  one of these environments and mints its token with named `permission-*`
  inputs; pull-request workflows never read it. Each step gets only the
  secrets it uses: PlatformIO steps see none, and the App token reaches only
  the version push. Git writes use the `rad-version-control` app token from
  `vars.RAD_VERSION_CONTROL_APP_ID` and `RAD_VERSION_CONTROL_PRIVATE_KEY`
  (an organization secret until it moves to these environments); do not add
  deploy keys or personal access tokens.

## Supabase

- The only Supabase project agents and workflows address is `acjajruwevyyatztbkdf`. Name it explicitly in every remote operation; never infer a project from a URL, environment variable, cached CLI link, neighboring repository or prior conversation.
- Workflows never read the organization secret `SUPABASE_ACCESS_TOKEN` (a Supabase management token) or any other Supabase key that is not bound to a protected environment; `.github/scripts/test_hil_evidence.py` fails if a workflow reads one.
- Firmware releases reach it only through the dashboard firmware API. PR hardware evidence videos go to its private `hil-evidence` bucket through the dashboard: `/api/internal/firmware/v1/pr-evidence` signs uploads and links for the PR workflow attempt's GitHub OIDC identity, inside that attempt's own folder.

## Documentation Sync

- The rad-app documentation hub imports `assembly-docs/` and
  `hardware/bom.csv` from `main` only. Make documentation changes on `main`;
  `staging` receives them through the `main` to `staging` merge. Never
  reconcile documentation on `staging` or rewrite `main` history.
- Every documentation or BOM change on `main` reaches the live site within
  minutes, deletions included. Ask AJ before removing or replacing written
  documentation.
- Keep `.github/workflows/trigger-assembly-docs.yml` as the main-only hub
  notifier, and keep `hardware/bom.csv` valid; the hub stops on an invalid CSV.

## Hardware and Assembly Content

- Keep mechanical designs in `hardware/cad/`, PCB projects in `hardware/pcb/`,
  and WireViz sources with their image dependencies in `hardware/cables/`.
- Preserve the harness pinout, wire specifications, and images unless the user
  requests a design change. Keep source provenance and the hardware license.
- Assembly documentation uses MDX and `meta.json` under `assembly-docs/`.
  Describe only designs that are actually present; do not invent build steps,
  a product BOM, or validation results.
- `hardware/bom.csv` is human-owned. Keep detailed cable components in
  the generated cable BOM and use a single harness assembly in a product BOM.
- Exclude generated diagrams, render outputs, credentials, editor caches, and
  local environment files from Git.
- After changing cable tooling or sources, render with
  `bash software/scripts/render-cables.sh` and verify the outputs and source dependencies.

## PR hardware validation

- PRs into `staging` or `main` that change the firmware directory, or the validation tooling (`software/scripts/hil/`, `pr-firmware.yml`, `hardware-run.yml`, `.github/scripts/hil_evidence.py`), build every hardware variant and run the exact staging bundle for the PR merge SHA on the shared Test Rig. Other PRs skip both; `Build validation` and `Hardware validation` then pass without work.
- `PR target policy`, `Build validation` and `Hardware validation` are required on `staging` and `main`.
- The rig records the product's camera for the whole run; `Hardware evidence` comments on the PR with each device's video and result, pass or fail. Video never decides a result.
- Merging a firmware change into `main` allocates the next version and publishes a signed candidate through `publish_firmware.yml`; staging merges do not.
- OSSM runs require the independent RS-485 guard on the rig to protect the motor; the harness refuses to flash otherwise (software/scripts/hil/README.md).
- Firmware bundles and hardware evidence are Actions artifacts, never tracked files.
- The reviewed harness and fixture inventory live outside the runner work directory.
- Never infer product identity or flash capacity from a COM port or advertising name.
- Follow software/scripts/hil/README.md for enrollment, shared-device locks, and rollout.
- When dashboard admission is enabled, PRs and merged firmware candidates share one priority queue. The rig finishes the active run before starting the next. Hold fixtures through `rig_lock`. A reviewed PR can still preempt a manual bench session. Its OSSM guard checks, including latch recovery before flashing, still apply.
- Mirror the shared PR harness files in `software/scripts/hil/` across LKBX, DTT, OSSM and RADR. Install the dedicated release queue worker from LKBX with `install-release-queue.ps1`.
- Keep Wi-Fi credentials, fixture identities, and raw device logs outside the repository.
- A missing device or incomplete three-minute observation must fail validation.
- After the soak, an OSSM run plays a fixed slow Stroke Engine pattern over BLE from the rig PC for two minutes and fails if any staging `RAD_HEALTH` heartbeat shows internal RAM below the budget in `software/scripts/hil/ossm_play.py`, or Wi-Fi, MQTT or the BLE link down (software/scripts/hil/README.md). Keep `mqtt`, `ble`, `ram_free`, `ram_largest` and `ram_min` in the staging heartbeat. Lower a floor only with rig measurements that justify it.

## Development display capture

- Development builds expose the read-only USB `screen` command; staging and production omit it.
- Follow docs/development-screen-capture.md; use the display mutex for snapshots and keep serial transmission outside it.
- Preserve the capture mirror when adding TFT bulk drawing paths. Keep capture files outside Git.

## Serial identity

- All firmware tracks expose the read-only boot/`info` identity described in docs/serial-identity.md.
- Keep one serial input reader; development screen commands register with it.
- Report target memory and measured memory separately; a label never authorizes flashing or motion.
- The only serial setting is the HAT switch (`hat off` / `hat auto`, next boot). Keep it serial-only; no BLE or app setting.
- Every build prints the `OSSM_HEALTH` record (boot, Wi-Fi, MQTT, heartbeat) that release hardware validation reads. Keep its fields stable and free of secrets; the staging-only `RAD_HEALTH` observer is separate.

## Development Safety

- Preserve the dedicated TLS/update task and MQTT pause behavior. Keep update protocol, checksum, reboot, and rollback behavior covered by native tests.
- Never commit credentials, local build products, or generated secrets.

## Public repository safety

- Pin every workflow action by full commit SHA with its version in a comment,
  and tools by exact version (PlatformIO as in `pr-firmware.yml`). Pass inputs
  and step outputs to scripts through `env:`, never `${{ }}` inside `run:`.
  Every workflow sets `permissions:`. A checkout sets
  `persist-credentials: false` unless its job pushes with the checkout's
  credentials; `.github/zizmor.yml` lists each exception with its reason.
- `public-checks.yml` (not a required check) runs actionlint, zizmor
  (`.github/zizmor.yml`) and `.github/scripts/test_workflow_secrets.py`, and
  scans the commits a pull request adds with gitleaks, using the rules in
  `.gitleaks.toml` (including Wi-Fi build flags). Allowlist only verified
  false positives, with a comment. Dependabot proposes new pins into
  `staging`.
