# Current limitations

- Compose owns the `robot` launch on WSL and builds the image locally when
  missing. A published, version-pinned distribution image and CI build are
  pending. The lighter rendering base remains under `docker/rendering` with
  its source attribution.
- The WSL container viewer uses an internal state stream. Camera and control handoffs
  are still files, now on container-local `tmpfs`; their longer-run behavior
  needs profiling and soak checks.
- Reopening a saved RTAB-Map database has triggered a `Memory::addLink`
  assertion. A short Compose restart reopened a saved wheel map, but a longer
  mapping and localization regression check is still needed. Preserve any
  failing database.
- RTAB-Map still writes and grows a database during mapping. The default
  container discards it on `down`; the optional saved-map volume can grow
  substantially and should be removed when no longer needed.
- WSL2 with Docker Desktop is the first validation target. Native Linux has a
  Compose override but has not been tested on a Linux desktop. Native Windows
  WSLC is unvalidated. Apple Silicon/lighter needs the separate Mac pass in
  the handover before it enters the public quickstart.
- Physical STS hardware is not configured or calibrated by the simulation
  setup. Mod101 tower clearance is limited for some inward arm poses, and its
  trajectory controllers do not plan around collisions.
- The Ringfour pairing, Camera Bot and Nav2-through-App flow still need the
  published-image integration and end-to-end verification.
